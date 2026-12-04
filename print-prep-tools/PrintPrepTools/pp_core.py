"""Shared logic: settings, documents, occurrences and the body scan every feature starts from."""

import json
import logging
import os
import re
import shutil
import sys
import tempfile

import adsk.core
import adsk.fusion

SCHEMA = 3
DATA_NAME = 'PrintPrepTools'
LEGACY_DATA_NAME = 'CricketTools'
_log = logging.getLogger(DATA_NAME)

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
    Stages into a sibling temp directory and renames atomically. The old folder is left in place.
    Returns the copied path or ''."""
    old, new = _data_base(LEGACY_DATA_NAME), _data_base(DATA_NAME)
    if os.path.isdir(new) or not os.path.isdir(old):
        return ''
    parent = os.path.dirname(os.path.abspath(new))
    os.makedirs(parent, exist_ok=True)
    staging = tempfile.mkdtemp(prefix='.migrate_' + DATA_NAME + '_', dir=parent)
    os.rmdir(staging)
    try:
        shutil.copytree(old, staging)
        os.rename(staging, new)
    except Exception:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return old


def _is_str_list(v):
    return isinstance(v, (list, tuple)) and all(isinstance(x, str) for x in v)


def _is_num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _merge_section(cfg_sec, user_sec, section_name):
    for k, v in user_sec.items():
        default = cfg_sec.get(k)
        if k in cfg_sec:
            if isinstance(default, bool):
                if not isinstance(v, bool):
                    _log.warning('config %s.%s must be bool; using default', section_name, k)
                    continue
            elif isinstance(default, list):
                if not _is_str_list(v):
                    _log.warning('config %s.%s must be a list of strings; using default', section_name, k)
                    continue
                v = list(v)
            elif isinstance(default, (int, float)):
                if v is None and section_name == 'placeholder' and k == 'max_density':
                    pass
                elif not _is_num(v):
                    _log.warning('config %s.%s must be a number; using default', section_name, k)
                    continue
            elif isinstance(default, str):
                if not isinstance(v, str):
                    _log.warning('config %s.%s must be a string; using default', section_name, k)
                    continue
        cfg_sec[k] = v


def load_config(path):
    """config.json holds settings only and is never written by the add-in."""
    cfg = json.loads(json.dumps(DEFAULTS))
    cfg['schema'] = 1
    if not os.path.exists(path):
        return cfg
    try:
        with open(path, encoding='utf-8') as f:
            user = json.load(f)
    except (OSError, ValueError) as e:
        _log.warning('failed to read config %s (%s); using defaults', path, e)
        return cfg
    if not isinstance(user, dict):
        _log.warning('config %s top level must be an object; using defaults', path)
        return cfg
    dict_sections = {'features', 'placeholder', 'mirror', 'export'}
    for k, v in user.items():
        if k in dict_sections:
            if not isinstance(v, dict):
                _log.warning('config %s must be an object; using default', k)
                continue
            _merge_section(cfg[k], v, k)
        elif k == 'printed_materials':
            if not _is_str_list(v):
                _log.warning('config printed_materials must be a list of strings; using default')
                continue
            cfg[k] = list(v)
        elif k == 'schema':
            if not (isinstance(v, int) and not isinstance(v, bool)):
                _log.warning('config schema must be an int; using default')
                continue
            cfg[k] = v
        elif k in ('dev', 'isolate_include_hidden', 'isolate_linked_bodies'):
            if not isinstance(v, bool):
                _log.warning('config %s must be a bool; using default', k)
                continue
            cfg[k] = v
        elif k in ('appearance', 'appearance_fallback'):
            if not isinstance(v, str) or (k == 'appearance' and not v.strip()):
                _log.warning('config %s must be a non-empty string; using default', k)
                continue
            cfg[k] = v
        else:
            cfg[k] = v
    return cfg


def load_json(path, default=None):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def save_json(path, data):
    parent = os.path.dirname(os.path.abspath(path))
    os.makedirs(parent, exist_ok=True)
    tmp_path = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=parent,
                                         prefix='.tmp_', suffix='.json', delete=False) as f:
            tmp_path = f.name
            json.dump(data, f, indent=2)
            f.write('\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, path)
    except Exception:
        if tmp_path:
            try:
                os.unlink(tmp_path)
            except OSError:
                pass
        raise


def load_state(path):
    state = load_json(path, {})
    if not isinstance(state, dict):
        state = {}
    state.setdefault('schema', 1)
    if not isinstance(state.get('export'), dict):
        state['export'] = {}
    return state


# ---------------------------------------------------------------- documents

def doc_name(doc):
    return doc.name.replace('\n', ' ').strip()


def tab_id(doc):
    """Per-session unique identifier for an open document tab (never collides for Untitled docs)."""
    cid = getattr(doc, 'creationId', None)
    return str(cid) if cid else str(id(doc))


def doc_id(doc):
    try:
        df = doc.dataFile
        if df and df.id:
            return df.id
    except Exception:
        pass
    return 'unsaved:' + tab_id(doc)


def design_of(doc):
    return adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))


def modified_docs(app):
    """Mapping {tab_id(doc): doc_name(doc)} for every open modified document."""
    out = {}
    for i in range(app.documents.count):
        try:
            d = app.documents.item(i)
            if d.isModified:
                out[tab_id(d)] = doc_name(d)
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
    skipped = []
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
                skipped.append('#{}'.format(i))
        if broken is not None:
            broken.extend(skipped)
        return out

    def walk(kids, parent):
        try:
            n = kids.count
        except Exception:
            skipped.append(parent + '+*')
            return
        for i in range(n):
            try:
                o = kids.item(i)
                path = o.fullPathName
            except Exception:
                skipped.append('{}+#{}'.format(parent, i))
                continue
            out.append(o)
            try:
                walk(o.childOccurrences, path)
            except Exception:
                skipped.append(path + '+*')

    walk(root.occurrences, '')
    if broken is not None:
        broken.extend(skipped)
    _log.warning(
        'allOccurrences failed; walked the tree instead: %d occurrence(s), unreadable: %s',
        len(out), ', '.join(skipped) if skipped else 'none')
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
    comp = nb.parentComponent
    try:
        did = doc_id(comp.parentDesign.parentDocument)
    except Exception:
        did = ''
    try:
        token = nb.entityToken
    except Exception:
        token = None
    if token:
        return did, token
    return did, comp.id, nb.name


def path_of(occ):
    return occ.fullPathName if occ else ''


def mat_name(body):
    return body.material.name if body.material else ''


def app_name(body):
    return body.appearance.name if body.appearance else ''


def is_printed(body, cfg):
    return mat_name(body) in cfg['printed_materials']


_DENSITY_TO_G_CM3 = {
    'g/cm^3': 1.0,
    'g/cm3': 1.0,
    'kg/mm^3': 1e6,
    'kg/mm3': 1e6,
    'kg/cm^3': 1e3,
    'kg/cm3': 1e3,
    'kg/m^3': 1e-3,
    'kg/m3': 1e-3,
    'g/mm^3': 1e3,
    'g/mm3': 1e3,
    'g/m^3': 1e-6,
    'g/m3': 1e-6,
}


def _density_scale(units):
    if not units or not isinstance(units, str):
        return 1.0
    norm = re.sub(r'\s+', '', units).lower().replace('\u00b3', '^3').replace('**3', '^3')
    scale = _DENSITY_TO_G_CM3.get(norm)
    if scale is not None:
        return scale
    _log.warning('unrecognized structural_Density units %r; assuming g/cm^3', units)
    return 1.0


def density(material, cache=None):
    """Material density normalized to g/cm^3, or None if unavailable."""
    if material is None:
        return None
    key = material.name
    if cache is not None and key in cache:
        return cache[key]
    try:
        p = adsk.core.FloatProperty.cast(material.materialProperties.itemById('structural_Density'))
        if p is not None and p.value is not None:
            val = float(p.value) * _density_scale(getattr(p, 'units', None))
        else:
            val = None
    except Exception:
        val = None
    if cache is not None:
        cache[key] = val
    return val


def _comp_cache_key(comp):
    cid = getattr(comp, 'id', None)
    if cid is None:
        return None
    try:
        did = doc_id(comp.parentDesign.parentDocument)
    except Exception:
        did = ''
    return did, cid


class Scan:
    """One pass over every body instance, shared by everything a command needs.

    Traverses top-down (root.occurrences -> occ.childOccurrences), caches per-component native body
    classification by (doc_id, comp.id) so occ.bRepBodies proxies are only created when a component
    has matching bodies, and memoizes zero-match subtrees to prune repeated COTS/linked assemblies
    in O(1). Falls back to all_occurrences() if a mock lacks root.occurrences."""

    def __init__(self, design, cfg, include_printed=True, include_placeholders=True):
        self.design = design
        self.printed, self.placeholders, self.errors = [], [], []
        self._density = {}
        self.count = 0
        self._include_printed = bool(include_printed)
        self._include_placeholders = bool(include_placeholders)
        printed = set(cfg['printed_materials']) if (include_printed or include_placeholders) else set()
        rule = cfg['placeholder'] if include_placeholders else {}
        ph_mats = set(rule.get('materials', ())) if include_placeholders else set()
        pats = []
        if include_placeholders:
            for p in rule.get('name_patterns', ()):
                try:
                    pats.append(re.compile(p, re.I))
                except (re.error, TypeError) as e:
                    _log.warning('ignoring invalid placeholder regex %r: %s', p, e)
        max_rho = rule.get('max_density') if include_placeholders else None

        comp_cache = {}
        subtree_cache = {}

        def classify_body(b):
            m = b.material
            name = m.name if m else ''
            if name in printed:
                return 'printed' if include_printed else None
            if include_placeholders:
                rho = density(m, self._density) if (max_rho is not None and m is not None) else None
                if (name in ph_mats or any(p.search(b.name) for p in pats)
                        or (rho is not None and rho <= max_rho)):
                    return 'placeholder'
            return None

        def classify_comp(comp):
            ck = _comp_cache_key(comp)
            if ck is not None and ck in comp_cache:
                return ck, comp_cache[ck]
            try:
                native_bodies = list(comp.bRepBodies)
            except Exception:
                info = {'error': True, 'printed_idx': (), 'placeholder_idx': (), 'body_errors': 0, 'count': 0}
                if ck is not None:
                    comp_cache[ck] = info
                return ck, info
            p_idx, ph_idx, b_err = [], [], 0
            for idx, nb in enumerate(native_bodies):
                try:
                    kind = classify_body(nb)
                    if kind == 'printed':
                        p_idx.append(idx)
                    elif kind == 'placeholder':
                        ph_idx.append(idx)
                except Exception:
                    b_err += 1
            info = {
                'error': False,
                'printed_idx': tuple(p_idx),
                'placeholder_idx': tuple(ph_idx),
                'body_errors': b_err,
                'count': len(native_bodies),
            }
            if ck is not None:
                comp_cache[ck] = info
            return ck, info

        def emit_occ(occ):
            """Classify an occurrence's own bodies; return (ck, had_match_or_error, body_count)."""
            try:
                comp = occ.component
            except Exception:
                self.errors.append(path_of(occ))
                return None, True, 0
            ck, info = classify_comp(comp)
            if info['error']:
                self.errors.append(path_of(occ))
                return ck, True, 0
            self.count += info['count']
            if info['body_errors']:
                p = path_of(occ) + '|?'
                for _ in range(info['body_errors']):
                    self.errors.append(p)
            p_idx = info['printed_idx']
            ph_idx = info['placeholder_idx']
            has_match = bool(p_idx or ph_idx)
            if has_match:
                try:
                    occ_bodies = list(occ.bRepBodies)
                except Exception:
                    self.errors.append(path_of(occ))
                    return ck, True, info['count']
                for idx in p_idx:
                    if idx < len(occ_bodies):
                        self.printed.append((occ, occ_bodies[idx]))
                for idx in ph_idx:
                    if idx < len(occ_bodies):
                        self.placeholders.append((occ, occ_bodies[idx]))
            return ck, (has_match or bool(info['body_errors'])), info['count']

        # 1) Root component bodies
        root = design.rootComponent
        try:
            root_bodies = list(root.bRepBodies)
        except Exception:
            root_bodies = []
            self.errors.append('ROOT')
        for b in root_bodies:
            self.count += 1
            try:
                kind = classify_body(b)
                if kind == 'printed':
                    self.printed.append((None, b))
                elif kind == 'placeholder':
                    self.placeholders.append((None, b))
            except Exception:
                self.errors.append('|?')

        # 2) Top-down traversal with O(1) subtree pruning for zero-match repeated components
        top_kids = None
        if hasattr(root, 'occurrences'):
            try:
                top_kids = root.occurrences
                _ = top_kids.count
            except Exception:
                top_kids = None

        if top_kids is not None:
            def walk_list(kids, parent_path):
                try:
                    n = kids.count
                except Exception:
                    self.errors.append(parent_path + '+*')
                    return True, 0
                any_active = False
                total_bodies = 0
                for i in range(n):
                    try:
                        occ = kids.item(i)
                    except Exception:
                        self.errors.append('{}+#{}'.format(parent_path, i))
                        any_active = True
                        continue
                    ck, own_active, own_bodies = emit_occ(occ)
                    total_bodies += own_bodies
                    if own_active:
                        any_active = True
                    cached_sub = subtree_cache.get(ck) if ck is not None else None
                    if cached_sub is not None and not cached_sub['active']:
                        self.count += cached_sub['child_bodies']
                        total_bodies += cached_sub['child_bodies']
                        continue
                    try:
                        child_kids = occ.childOccurrences
                        child_n = child_kids.count
                    except Exception:
                        self.errors.append((path_of(occ) or parent_path) + '+*')
                        any_active = True
                        continue
                    if child_n > 0:
                        sub_active, sub_bodies = walk_list(child_kids, path_of(occ))
                        total_bodies += sub_bodies
                        if sub_active:
                            any_active = True
                        if ck is not None and ck not in subtree_cache:
                            subtree_cache[ck] = {'active': sub_active, 'child_bodies': sub_bodies}
                    elif ck is not None and ck not in subtree_cache:
                        subtree_cache[ck] = {'active': False, 'child_bodies': 0}
                return any_active, total_bodies

            walk_list(top_kids, '')
        else:
            for occ in all_occurrences(root, self.errors):
                emit_occ(occ)

    def error_text(self):
        if not self.errors:
            return ''
        names = ', '.join(str(e) for e in self.errors[:5]) + (', ...' if len(self.errors) > 5 else '')
        return '{} item(s) could not be read (broken reference?) and were skipped: {}'.format(
            len(self.errors), names)

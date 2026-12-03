"""Light bulb changes shared by the visibility features (isolate, placeholders)."""

import collections

try:
    from . import pp_core as core
except ImportError:
    import pp_core as core


def change(kind, path, entity, want, name=None):
    return {'kind': kind, 'path': path, 'name': name, 'entity': entity, 'want': want}


def _depth(c):
    return c['path'].count('+') if c['path'] else -1


def ordered(changes):
    """Turn occurrences on parents-first and off children-first, bodies/folders in between, so every
    light bulb is written while its parents are on (child writes under a hidden parent are unreliable)."""
    ons = sorted((c for c in changes if c['kind'] == 'occ' and c['want']), key=_depth)
    rest = [c for c in changes if c['kind'] != 'occ']
    offs = sorted((c for c in changes if c['kind'] == 'occ' and not c['want']), key=_depth, reverse=True)
    return ons + rest + offs


def apply(changes, progress=None, every=25):
    """Idempotent: only writes values that differ. Returns (writes, completed)."""
    seq = ordered(changes)
    writes = 0
    for i, c in enumerate(seq):
        if progress and i % every == 0 and progress(i, len(seq)) is False:
            return writes, False
        e = c['entity']
        try:
            if c['kind'] == 'folder':
                if e.isBodiesFolderLightBulbOn != c['want']:
                    e.isBodiesFolderLightBulbOn = c['want']
                    writes += 1
            elif e.isLightBulbOn != c['want']:
                e.isLightBulbOn = c['want']
                writes += 1
        except Exception:
            c['failed'] = True
    return writes, True


def counts(changes):
    c = collections.Counter(x['kind'] for x in changes)
    return 'occurrences {}, bodies {}, bodies folders {}'.format(c['occ'], c['body'], c['folder'])


class Owner:
    """Whether a component is owned by the active design (else its body light bulbs live in a linked doc)."""

    def __init__(self, design):
        self.home = core.doc_id(design.parentDocument)
        self._c = {}

    def owned(self, comp):
        k = comp.id
        if k not in self._c:
            try:
                self._c[k] = core.doc_id(comp.parentDesign.parentDocument) == self.home
            except Exception:
                self._c[k] = False
        return self._c[k]

"""Load fixtures written by tools/fixture_exporter."""

import json
from pathlib import Path

from .mesh import Mesh

FORMAT = 'prismatic-fixture/1'


def _read(path):
    with open(path) as f:
        data = json.load(f)
    if data.get('format') != FORMAT:
        raise ValueError('{}: unsupported fixture format {!r}'.format(path, data.get('format')))
    if data.get('units') != 'mm':
        raise ValueError('{}: expected units mm, got {!r}'.format(path, data.get('units')))
    return data


def load_mesh(path):
    """A mesh_<refinement>.json as (Mesh, metadata). Metadata keeps everything except the
    big arrays, including 'groups' (per-label is_planar and area)."""
    data = _read(path)
    mesh = Mesh(data.pop('vertices'), data.pop('triangles'), data.pop('face_groups', None))
    return mesh, data


def load_part(path):
    """A part.json: the ground-truth B-rep dict (faces, edges, volume, bbox)."""
    return _read(path)['brep']


def fixture_dirs(root):
    """Every fixture directory under root (those containing a part.json), sorted."""
    return sorted(p.parent for p in Path(root).glob('*/part.json'))

import json
from pathlib import Path

import pytest

from prismatic.fixtures import fixture_dirs, load_mesh, load_part

REPO_FIXTURES = Path(__file__).resolve().parents[2] / 'fixtures'


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data))


def test_load_mesh_round_trip(tmp_path):
    write(tmp_path / 'part_a' / 'mesh_low.json', {
        'format': 'prismatic-fixture/1', 'units': 'mm', 'refinement': 'low',
        'vertices': [0, 0, 0, 1, 0, 0, 0, 1, 0],
        'triangles': [0, 1, 2],
        'face_groups': [0],
        'groups': [{'label': 0, 'is_planar': True, 'area_mm2': 0.5}],
    })
    mesh, meta = load_mesh(tmp_path / 'part_a' / 'mesh_low.json')
    assert mesh.vertices.shape == (3, 3)
    assert mesh.face_groups.tolist() == [0]
    assert meta['refinement'] == 'low'
    assert 'vertices' not in meta


def test_rejects_wrong_units(tmp_path):
    write(tmp_path / 'part.json', {'format': 'prismatic-fixture/1', 'units': 'cm', 'brep': {}})
    with pytest.raises(ValueError, match='units'):
        load_part(tmp_path / 'part.json')


def test_fixture_dirs(tmp_path):
    for name in ('b', 'a'):
        write(tmp_path / name / 'part.json', {'format': 'prismatic-fixture/1', 'units': 'mm', 'brep': {}})
    (tmp_path / 'not_a_fixture').mkdir()
    assert [p.name for p in fixture_dirs(tmp_path)] == ['a', 'b']


@pytest.mark.parametrize('fixture', fixture_dirs(REPO_FIXTURES), ids=lambda p: p.name)
def test_exported_fixtures_are_consistent(fixture):
    """Every exported fixture loads, and each mesh matches its part's size."""
    part = load_part(fixture / 'part.json')
    lo, hi = part['bbox_mm']['min'], part['bbox_mm']['max']
    part_diag = sum((h - l) ** 2 for l, h in zip(lo, hi)) ** 0.5
    meshes = sorted(fixture.glob('mesh_*.json'))
    assert meshes, 'no mesh_*.json files'
    for path in meshes:
        mesh, meta = load_mesh(path)
        assert mesh.diagonal == pytest.approx(part_diag, rel=1e-3)
        assert (mesh.face_groups >= 0).mean() > 0.99, 'most triangles should be in a face group'
        assert mesh.face_groups.max() < len(meta['groups'])

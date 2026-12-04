"""Comprehensive offline verification tests for the mesh-to-solid audit overhaul.

Covers:
- AST undefined-global & zero-`adsk`-in-core contract checks across addin/, tools/, and core/src/prismatic/.
- Exact numerical parity & speed bounds for 2-level Morton AABB `point_to_triangle_distance` and batched `bidirectional_deviation`.
- Analytic Jacobian vs central finite-difference parity for Cylinder, Cone, and Torus `refine()`, plus zero-angle cone guard.
- `Mesh` NaN/Inf validation, cached read-only derived arrays, and 27-neighbor cell-boundary `welded()` crack prevention.
- Add-in hot-reload eviction in `PrismaticMeshToSolid.stop()`, `Document.creationId` check, `isLightBulbOn` resilience,
  `_blends()` index caching, and `fixture_exporter` per-refinement cleanup.
- Lightweight scaling smoke tests (5k-10k tris) for `point_to_triangle_distance`, `_describe_patches`, and `mirror_plane`.
"""

import ast
import builtins
import importlib.util
import os
import sys
import time
import warnings
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from prismatic import Mesh
from prismatic.intent import mirror_plane
from prismatic.primitives import (
    Cone,
    Cylinder,
    Plane,
    Torus,
    _PARAMS,
    _residual_and_jacobian,
    from_brep,
    refine,
)
from prismatic.segment import Segmentation, _describe_patches
from prismatic.topology import Topology

REPO_ROOT = Path(__file__).resolve().parents[2]
ADDIN_DIR = REPO_ROOT / 'addin' / 'PrismaticMeshToSolid'
TOOLS_DIR = REPO_ROOT / 'tools'
CORE_SRC = REPO_ROOT / 'core' / 'src' / 'prismatic'


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


convert = _load_module('test_overhaul_convert', ADDIN_DIR / 'convert.py')
fixture_exporter = _load_module('test_overhaul_fixture_exporter', TOOLS_DIR / 'fixture_exporter' / 'fixture_exporter.py')


# ---------------------------------------------------------------------------
# 1. AST undefined-global & zero-adsk-in-core contract tests
# ---------------------------------------------------------------------------


def _iter_project_python_files():
    files = []
    for root_dir in (CORE_SRC, ADDIN_DIR, TOOLS_DIR):
        for dirpath, dirnames, filenames in os.walk(root_dir):
            # Exclude vendored third-party packages under addin/PrismaticMeshToSolid/lib/
            dirnames[:] = [d for d in dirnames if d not in ('lib', '__pycache__', '.venv')]
            for fn in sorted(filenames):
                if fn.endswith('.py'):
                    files.append(Path(dirpath) / fn)
    return files


def _bound_names_in_target(node):
    names = set()
    if isinstance(node, ast.Name):
        names.add(node.id)
    elif isinstance(node, (ast.Tuple, ast.List)):
        for elt in node.elts:
            names.update(_bound_names_in_target(elt))
    elif isinstance(node, ast.Starred):
        names.update(_bound_names_in_target(node.value))
    return names


def _collect_block_bindings(stmts):
    """Collect names bound directly in a scope's statement list (excluding nested defs/classes)."""
    bound = set()

    def walk(node):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            bound.add(node.name)
            return
        if isinstance(node, ast.ClassDef):
            bound.add(node.name)
            return
        if isinstance(node, (ast.Lambda, ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)):
            return
        if isinstance(node, ast.Import):
            for alias in node.names:
                bound.add(alias.asname or alias.name.split('.')[0])
            return
        if isinstance(node, ast.ImportFrom):
            for alias in node.names:
                if alias.name != '*':
                    bound.add(alias.asname or alias.name)
            return
        if isinstance(node, ast.Assign):
            for t in node.targets:
                bound.update(_bound_names_in_target(t))
        elif isinstance(node, ast.AnnAssign):
            bound.update(_bound_names_in_target(node.target))
        elif isinstance(node, ast.AugAssign):
            bound.update(_bound_names_in_target(node.target))
        elif isinstance(node, (ast.For, ast.AsyncFor)):
            bound.update(_bound_names_in_target(node.target))
        elif isinstance(node, (ast.With, ast.AsyncWith)):
            for item in node.items:
                if item.optional_vars is not None:
                    bound.update(_bound_names_in_target(item.optional_vars))
        elif isinstance(node, ast.ExceptHandler):
            if node.name:
                bound.add(node.name)
        elif isinstance(node, ast.NamedExpr):
            bound.update(_bound_names_in_target(node.target))
        elif isinstance(node, (ast.Global, ast.Nonlocal)):
            bound.update(node.names)
        for child in ast.iter_child_nodes(node):
            walk(child)

    for s in stmts:
        walk(s)
    return bound


def _find_undefined_names(source_path):
    """Lightweight AST lexical-scope analyzer returning [(lineno, name)] for undefined symbols."""
    tree = ast.parse(source_path.read_text(encoding='utf-8'), filename=str(source_path))
    builtin_names = set(dir(builtins)) | {'__file__', '__name__', '__package__', '__doc__', '__spec__', '__builtins__'}
    undefined = []

    def check_expr(node, env):
        if node is None:
            return
        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
            if node.id not in env:
                undefined.append((node.lineno, node.id))
            return
        if isinstance(node, ast.Lambda):
            for d in node.args.defaults + node.args.kw_defaults:
                check_expr(d, env)
            arg_names = {a.arg for a in node.args.posonlyargs + node.args.args + node.args.kwonlyargs}
            if node.args.vararg:
                arg_names.add(node.args.vararg.arg)
            if node.args.kwarg:
                arg_names.add(node.args.kwarg.arg)
            check_expr(node.body, env | arg_names)
            return
        if isinstance(node, (ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)):
            cur = set(env)
            for gen in node.generators:
                check_expr(gen.iter, cur)
                cur |= _bound_names_in_target(gen.target)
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

    def check_stmts(stmts, outer_env, is_class=False):
        local_env = outer_env | _collect_block_bindings(stmts)
        # Inside a class body, methods do NOT see class-scope variables as closures,
        # so nested functions inside a class inherit `outer_env` instead of `local_env`.
        nested_env = outer_env if is_class else local_env
        for stmt in stmts:
            if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef)):
                for dec in stmt.decorator_list:
                    check_expr(dec, local_env)
                for d in stmt.args.defaults + stmt.args.kw_defaults:
                    check_expr(d, local_env)
                for a in stmt.args.posonlyargs + stmt.args.args + stmt.args.kwonlyargs:
                    if a.annotation is not None:
                        check_expr(a.annotation, local_env)
                if stmt.returns is not None:
                    check_expr(stmt.returns, local_env)
                arg_names = {a.arg for a in stmt.args.posonlyargs + stmt.args.args + stmt.args.kwonlyargs}
                if stmt.args.vararg:
                    arg_names.add(stmt.args.vararg.arg)
                if stmt.args.kwarg:
                    arg_names.add(stmt.args.kwarg.arg)
                check_stmts(stmt.body, nested_env | arg_names, is_class=False)
            elif isinstance(stmt, ast.ClassDef):
                for dec in stmt.decorator_list:
                    check_expr(dec, local_env)
                for base in stmt.bases:
                    check_expr(base, local_env)
                for kw in stmt.keywords:
                    check_expr(kw.value, local_env)
                check_stmts(stmt.body, local_env, is_class=True)
            elif isinstance(stmt, (ast.Import, ast.ImportFrom, ast.Global, ast.Nonlocal, ast.Pass, ast.Break, ast.Continue)):
                continue
            elif isinstance(stmt, ast.If):
                check_expr(stmt.test, local_env)
                check_stmts(stmt.body, local_env, is_class=is_class)
                check_stmts(stmt.orelse, local_env, is_class=is_class)
            elif isinstance(stmt, (ast.For, ast.AsyncFor)):
                check_expr(stmt.iter, local_env)
                check_stmts(stmt.body, local_env, is_class=is_class)
                check_stmts(stmt.orelse, local_env, is_class=is_class)
            elif isinstance(stmt, ast.While):
                check_expr(stmt.test, local_env)
                check_stmts(stmt.body, local_env, is_class=is_class)
                check_stmts(stmt.orelse, local_env, is_class=is_class)
            elif isinstance(stmt, (ast.With, ast.AsyncWith)):
                for item in stmt.items:
                    check_expr(item.context_expr, local_env)
                check_stmts(stmt.body, local_env, is_class=is_class)
            elif isinstance(stmt, ast.Try):
                check_stmts(stmt.body, local_env, is_class=is_class)
                for handler in stmt.handlers:
                    if handler.type is not None:
                        check_expr(handler.type, local_env)
                    check_stmts(handler.body, local_env, is_class=is_class)
                check_stmts(stmt.orelse, local_env, is_class=is_class)
                check_stmts(stmt.finalbody, local_env, is_class=is_class)
            else:
                check_expr(stmt, local_env)

    check_stmts(tree.body, builtin_names, is_class=False)
    return undefined


def test_ast_zero_undefined_globals_across_repo():
    py_files = _iter_project_python_files()
    assert len(py_files) >= 15
    failures = {}
    for path in py_files:
        undef = _find_undefined_names(path)
        if undef:
            failures[str(path.relative_to(REPO_ROOT))] = undef
    assert not failures, f'Undefined global symbols detected: {failures}'


def test_zero_adsk_imports_in_core():
    core_files = sorted(CORE_SRC.rglob('*.py'))
    assert len(core_files) >= 10
    offenders = []
    for path in core_files:
        tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == 'adsk' or alias.name.startswith('adsk.'):
                        offenders.append((str(path.relative_to(REPO_ROOT)), node.lineno, alias.name))
            elif isinstance(node, ast.ImportFrom):
                mod = node.module or ''
                if mod == 'adsk' or mod.startswith('adsk.'):
                    offenders.append((str(path.relative_to(REPO_ROOT)), node.lineno, mod))
    assert not offenders, f'Fusion adsk imports found in core: {offenders}'


# ---------------------------------------------------------------------------
# 2. Spatial-hashed point_to_triangle_distance & batched bidirectional_deviation
# ---------------------------------------------------------------------------


def _brute_force_p2t(points, vertices, triangles):
    """Reference brute-force Ericson 5.1.5 exact point-to-triangle distance."""
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    verts = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    tris = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    idx = convert._TriangleIndex(verts, tris)
    out = np.empty(len(pts), dtype=np.float64)
    n_t = len(tris)
    for i in range(len(pts)):
        p_idx = np.zeros(n_t, dtype=np.int64)
        t_idx = np.arange(n_t, dtype=np.int64)
        d_sq = idx.ericson_pairs_sq(pts[i:i + 1], p_idx, t_idx)
        out[i] = float(np.sqrt(max(float(d_sq.min()), 0.0)))
    return out


def _sphere_mesh(n_lat=71, n_lon=71, radius=20.0):
    theta = np.linspace(0.05, np.pi - 0.05, n_lat)
    phi = np.linspace(0.0, 2.0 * np.pi, n_lon, endpoint=False)
    T, P = np.meshgrid(theta, phi, indexing='ij')
    verts = np.c_[
        (radius * np.sin(T) * np.cos(P)).ravel(),
        (radius * np.sin(T) * np.sin(P)).ravel(),
        (radius * np.cos(T)).ravel(),
    ]
    tris = []
    for i in range(n_lat - 1):
        for j in range(n_lon):
            jn = (j + 1) % n_lon
            a, b, c, d = i * n_lon + j, i * n_lon + jn, (i + 1) * n_lon + j, (i + 1) * n_lon + jn
            tris.append([a, b, c])
            tris.append([b, d, c])
    return verts, np.asarray(tris, dtype=np.int64)


@pytest.mark.parametrize('n_tris', [60, 350, 2000])
def test_spatial_p2t_exact_parity_vs_brute_force(n_tris):
    rng = np.random.default_rng(100 + n_tris)
    verts = rng.uniform(-25.0, 25.0, size=(max(40, n_tris // 2), 3))
    tris = rng.integers(0, len(verts), size=(n_tris, 3))
    # Inject a few giant spanning triangles and degenerate collinear triangles
    extra_v = np.array([
        [-100.0, -100.0, 0.0],
        [100.0, -100.0, 0.0],
        [0.0, 100.0, 0.0],
        [5.0, 5.0, 5.0],
        [6.0, 5.0, 5.0],
        [7.0, 5.0, 5.0],
    ])
    base = len(verts)
    verts = np.vstack([verts, extra_v])
    tris = np.vstack([tris, [[base, base + 1, base + 2], [base + 3, base + 4, base + 5]]])
    pts = np.vstack([
        rng.uniform(-30.0, 30.0, size=(80, 3)),
        rng.uniform(-120.0, 120.0, size=(20, 3)),
        verts[rng.choice(len(verts), 20, replace=False)] + rng.normal(0.0, 0.01, (20, 3)),
    ])

    with warnings.catch_warnings():
        warnings.simplefilter('error', RuntimeWarning)
        got = convert.point_to_triangle_distance(pts, verts, tris, chunk=31)
    ref = _brute_force_p2t(pts, verts, tris)
    np.testing.assert_allclose(got, ref, atol=1e-12, rtol=1e-12)


def test_batched_bidirectional_deviation_exact_parity_and_speed():
    verts, tris = _sphere_mesh(n_lat=71, n_lon=71, radius=20.0)  # ~9,940 tris
    chunk_t = len(tris) // 25
    faces = []
    for fi in range(25):
        ft = tris[fi * chunk_t:(fi + 1) * chunk_t]
        u, inv = np.unique(ft, return_inverse=True)
        fv = verts[u].copy()
        if fi == 7:
            # Radial outward shift of exactly +0.4 mm on face #7
            fv = fv * (1.0 + 0.4 / 20.0)
        faces.append((fi, 'sphere', fv, inv.reshape(-1, 3)))

    t0 = time.perf_counter()
    res = convert.bidirectional_deviation(verts, tris, faces, mesh_sample=1000, body_sample=1000, tol=0.05)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0

    assert elapsed_ms < 500.0, f'bidirectional_deviation too slow: {elapsed_ms:.1f} ms'
    assert res is not None
    assert res['worst_faces']
    assert res['worst_faces'][0][0] == 7
    assert res['worst_faces'][0][2] == pytest.approx(0.4, abs=0.02)

    # Also verify exact numerical parity between batched bidirectional_deviation and brute-force reference
    small_v, small_t = _sphere_mesh(n_lat=12, n_lon=12, radius=10.0)
    s_chunk = len(small_t) // 4
    s_faces = []
    for fi in range(4):
        ft = small_t[fi * s_chunk:(fi + 1) * s_chunk]
        u, inv = np.unique(ft, return_inverse=True)
        fv = small_v[u] * (1.03 if fi == 2 else 1.0)
        s_faces.append((fi, 'sphere', fv, inv.reshape(-1, 3)))
    batched = convert.bidirectional_deviation(small_v, small_t, s_faces, mesh_sample=200, body_sample=400, tol=0.05)
    ref_face_max = float(_brute_force_p2t(s_faces[2][2], small_v, small_t).max())
    assert batched['worst_faces'][0][0] == 2
    assert batched['worst_faces'][0][2] == pytest.approx(ref_face_max, abs=1e-12)


# ---------------------------------------------------------------------------
# 3. Analytic refine() Jacobians parity vs finite differences + zero-angle cone guard
# ---------------------------------------------------------------------------


def test_analytic_jacobians_match_central_finite_differences():
    rng = np.random.default_rng(77)
    ang = rng.uniform(0.0, 2.0 * np.pi, 60)
    h = rng.uniform(-8.0, 8.0, 60)
    eps = 1e-6

    cases = [
        (
            Cylinder(np.array([0.3, -0.2, 0.5]), np.array([0.05, -0.03, 1.0]), 9.7),
            np.c_[10.0 * np.cos(ang), 10.0 * np.sin(ang), h] + rng.normal(0.0, 0.1, (60, 3)),
        ),
        (
            Cone(np.array([0.2, -0.1, -11.5]), np.array([0.02, 0.04, 1.0]), 0.39),
            np.c_[(5.0 + 0.4 * h) * np.cos(ang), (5.0 + 0.4 * h) * np.sin(ang), h] + rng.normal(0.0, 0.1, (60, 3)),
        ),
        (
            Torus(np.array([0.1, -0.2, 0.15]), np.array([-0.03, 0.02, 1.0]), 14.8, 3.1),
            np.c_[
                (15.0 + 3.0 * np.cos(h)) * np.cos(ang),
                (15.0 + 3.0 * np.cos(h)) * np.sin(ang),
                3.0 * np.sin(h),
            ] + rng.normal(0.0, 0.1, (60, 3)),
        ),
    ]

    for surf, pts in cases:
        x = _PARAMS[surf.kind][0](surf)
        r0, jac = _residual_and_jacobian(surf.kind, x, pts)
        fd = np.zeros_like(jac)
        for j in range(len(x)):
            xp = x.copy()
            xm = x.copy()
            xp[j] += eps
            xm[j] -= eps
            rp, _ = _residual_and_jacobian(surf.kind, xp, pts)
            rm, _ = _residual_and_jacobian(surf.kind, xm, pts)
            fd[:, j] = (rp - rm) / (2.0 * eps)
        np.testing.assert_allclose(jac, fd, atol=1e-5, rtol=1e-5)

        # Also verify refine() converges cleanly and matches exact signed_distance residuals
        refined = refine(surf, pts, iterations=30)
        assert refined.distance(pts).mean() < surf.distance(pts).mean()


def test_from_brep_zero_half_angle_cone_guard():
    # Zero half-angle cone with positive radius falls back cleanly to Cylinder without divide-by-zero
    s = from_brep({
        'type': 'cone',
        'params': {
            'origin_mm': [1.0, 2.0, 3.0],
            'axis': [0.0, 0.0, 1.0],
            'halfAngle_rad': 0.0,
            'radius_mm': 5.0,
        },
    })
    assert isinstance(s, Cylinder)
    assert s.radius == pytest.approx(5.0)

    # Zero half-angle AND zero radius returns None cleanly
    assert from_brep({
        'type': 'cone',
        'params': {
            'origin_mm': [0.0, 0.0, 0.0],
            'axis': [0.0, 0.0, 1.0],
            'halfAngle_rad': 1e-15,
            'radius_mm': 0.0,
        },
    }) is None


# ---------------------------------------------------------------------------
# 4. Mesh NaN/Inf rejection, cached read-only properties, cell-boundary welding
# ---------------------------------------------------------------------------


@pytest.mark.parametrize('bad_val', [np.nan, np.inf, -np.inf])
def test_mesh_rejects_non_finite_vertices(bad_val):
    verts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, bad_val, 0.0]])
    tris = np.array([[0, 1, 2]])
    with pytest.raises(ValueError, match='finite'):
        Mesh(verts, tris)


def test_mesh_cached_properties_are_readonly_and_invalidatable():
    verts = np.array([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [2.0, 2.0, 0.0]])
    tris = np.array([[0, 1, 2], [1, 3, 2]])
    m = Mesh(verts, tris)

    n1 = m.triangle_normals()
    n2 = m.triangle_normals()
    a1 = m.triangle_areas()
    c1 = m.triangle_centres()
    adj1 = m.adjacent_triangles()
    bb1 = m.bbox
    d1 = m.diagonal

    assert n1 is n2
    assert a1 is m.triangle_areas()
    assert c1 is m.triangle_centres()
    assert adj1 is m.adjacent_triangles()
    assert bb1[0] is m.bbox[0]
    assert d1 == m.diagonal

    for arr in (n1, a1, c1, adj1, bb1[0], bb1[1]):
        assert arr.flags.writeable is False
        with pytest.raises(ValueError):
            arr[...] = 0

    m.invalidate_cache()
    assert m.triangle_normals() is not n1


def test_welded_prevents_cell_boundary_cracks():
    tol = 1e-6
    eps = 4e-10  # 8e-10 < tol, straddling exact integer cell boundaries k * tol
    # Two triangles sharing an edge whose endpoints sit across X, Y, Z and 3D-corner cell boundaries
    verts = np.array([
        [tol - eps, 2 * tol - eps, 3 * tol - eps],  # 0 (straddles corner with 3)
        [1.0, 0.0, 0.0],                             # 1
        [5 * tol - eps, 0.0, 0.0],                   # 2 (straddles X boundary with 4)
        [tol + eps, 2 * tol + eps, 3 * tol + eps],   # 3 (distance ~1.39e-9 < tol from 0)
        [5 * tol + eps, 0.0, 0.0],                   # 4 (distance 8e-10 < tol from 2)
        [1.0, 1.0, 0.0],                             # 5
        [1.0 + 3 * tol, 1.0, 0.0],                   # 6 (outside tol from 5 -> must NOT merge)
    ], dtype=np.float64)
    tris = np.array([[0, 1, 2], [3, 4, 5], [4, 5, 6]], dtype=np.int64)
    welded = Mesh(verts, tris).welded(tol)

    # Vertices 0&3 and 2&4 must merge -> 5 unique vertices instead of 7, and triangles 0 & 1 share an edge!
    assert len(welded.vertices) == 5
    adj = welded.adjacent_triangles()
    assert len(adj) == 2
    assert {tuple(sorted(p)) for p in adj.tolist()} == {(0, 1), (1, 2)}


# ---------------------------------------------------------------------------
# 5. Add-in lifecycle hot-reload, creationId check, isLightBulbOn, _blends cache, fixture cleanup
# ---------------------------------------------------------------------------


def test_addin_stop_evicts_cached_convert_module(monkeypatch):
    addin = _load_module('test_overhaul_addin', ADDIN_DIR / 'PrismaticMeshToSolid.py')
    sentinel_mod = SimpleNamespace(marker='loaded')
    addin._convert_module = sentinel_mod
    sys.modules[addin.CONVERT_MODULE_NAME] = sentinel_mod

    ui = SimpleNamespace(
        allToolbarPanels=SimpleNamespace(itemById=lambda pid: None),
        commandDefinitions=SimpleNamespace(itemById=lambda cid: None),
    )
    fake_adsk = SimpleNamespace(core=SimpleNamespace(Application=SimpleNamespace(get=lambda: SimpleNamespace(userInterface=ui))))
    monkeypatch.setattr(addin, 'adsk', fake_adsk)

    addin.stop(None)
    assert addin._convert_module is None
    assert addin.CONVERT_MODULE_NAME not in sys.modules


def test_same_design_uses_creation_id_with_object_equality_fallback():
    doc_a1 = SimpleNamespace(creationId='doc-uuid-1')
    doc_a2 = SimpleNamespace(creationId='doc-uuid-1')
    doc_b = SimpleNamespace(creationId='doc-uuid-2')

    # Distinct wrapper objects sharing creationId -> True
    assert convert._same_design(SimpleNamespace(parentDocument=doc_a1), SimpleNamespace(parentDocument=doc_a2)) is True
    # Distinct creationIds -> False
    assert convert._same_design(SimpleNamespace(parentDocument=doc_a1), SimpleNamespace(parentDocument=doc_b)) is False
    # Fallback when mocks lack parentDocument / creationId
    d = SimpleNamespace(name='mock')
    assert convert._same_design(d, d) is True
    assert convert._same_design(d, SimpleNamespace(name='other')) is False
    assert convert._same_design(None, d) is False


def test_convert_ignores_lightbulb_runtime_error(monkeypatch):
    from test_addin_and_tools import _FakeCollection, _FakeTimeline, _box_triangles, _make_fake_adsk

    tl = _FakeTimeline()
    progress = SimpleNamespace(
        isCancelButtonShown=False,
        message='',
        progressValue=0,
        wasCancelled=False,
        show=lambda *a: None,
        hide=lambda: None,
    )
    app = SimpleNamespace(
        activeProduct=None,
        userInterface=SimpleNamespace(createProgressDialog=lambda: progress),
    )
    fake = _make_fake_adsk(app=app)
    monkeypatch.setattr(convert, 'adsk', fake)

    doc = SimpleNamespace(creationId='same-doc')
    design = SimpleNamespace(
        _is_design=True,
        parentDocument=doc,
        designType=fake.fusion.DesignTypes.DirectDesignType,
        timeline=tl,
        userParameters=SimpleNamespace(itemByName=lambda n: None, add=lambda *a: None),
    )
    app.activeProduct = SimpleNamespace(_is_design=True, parentDocument=SimpleNamespace(creationId='same-doc'))
    comp = SimpleNamespace(parentDesign=design)

    class _ReadOnlyBulbMeshBody:
        nativeObject = None
        parentComponent = comp

        @property
        def isLightBulbOn(self):
            return True

        @isLightBulbOn.setter
        def isLightBulbOn(self, value):
            raise RuntimeError('mesh body visibility locked')

    box_faces = _box_triangles(0, 10, 0, 10, 0, 10)
    dummy_mesh = Mesh(
        np.vstack([v for _, _, v, _ in box_faces]),
        np.vstack([t + 4 * i for i, (_, _, _, t) in enumerate(box_faces)]),
    )
    dummy_seg = SimpleNamespace(left_sharp=[], surfaces=[], labels=np.zeros(len(dummy_mesh.triangles), int))
    dummy_body = SimpleNamespace(isSolid=True, volume=1.0, faces=_FakeCollection())

    monkeypatch.setattr(convert, '_read_mesh', lambda mb: dummy_mesh)
    monkeypatch.setattr(convert, 'fine', lambda m: True)
    monkeypatch.setattr(convert, 'segment_strips', lambda m, check_cancel=None: dummy_seg)
    monkeypatch.setattr(convert, 'regularize', lambda m, s: s)
    monkeypatch.setattr(convert, 'patch_unbounded', lambda m, s: s)
    monkeypatch.setattr(convert, 'sharp_topology', lambda m, s, b, k: (Topology([], [], []), set()))
    monkeypatch.setattr(convert, '_definition', lambda t, m, s: SimpleNamespace(createBody=lambda: dummy_body, outcomeInfo=[]))
    monkeypatch.setattr(convert, '_add_body', lambda c, b: dummy_body)
    monkeypatch.setattr(convert, '_blends', lambda c, b, *a, **kw: (dummy_body, set()))
    monkeypatch.setattr(convert, '_deviation', lambda *a, **kw: None)

    report = convert.convert(_ReadOnlyBulbMeshBody())
    assert 'Result: solid' in report


def test_blends_caches_edge_index_across_failures_and_invalidates_on_success(monkeypatch):
    from test_addin_and_tools import _FakeCollection, _FakePoint3D, _FakeTimeline, _make_fake_adsk

    fake = _make_fake_adsk(app=SimpleNamespace(measureManager=None))
    monkeypatch.setattr(convert, 'adsk', fake)

    index_calls = [0]
    real_index = convert._index

    def counting_index(body):
        index_calls[0] += 1
        return real_index(body)

    monkeypatch.setattr(convert, '_index', counting_index)
    monkeypatch.setattr(convert, 'sharp_edges', lambda m, s, b: [[np.array([[0.0, 0.0, 0.0]])], [np.array([[0.0, 0.0, 0.0]])]])
    monkeypatch.setattr(convert, '_touching', lambda m, l: {(2, 3), (3, 2)})

    ev = SimpleNamespace(
        getParameterExtents=lambda: (True, 0.0, 1.0),
        getPointsAtParameters=lambda ts: (True, [_FakePoint3D(0.0, 0.0, 0.0) for _ in ts]),
    )
    body = SimpleNamespace(edges=_FakeCollection([SimpleNamespace(isDegenerate=False, evaluator=ev, faces=_FakeCollection())]))

    attempts = [0]

    class _FilletFeatures:
        def createInput(self):
            return SimpleNamespace(edgeSetInputs=SimpleNamespace(addConstantRadiusEdgeSet=lambda *a: None))

        def add(self, inp):
            attempts[0] += 1
            # Fail batch (0,1), succeed singleton (0,), fail singleton (1,)
            if attempts[0] == 2:
                return SimpleNamespace(
                    healthState=fake.fusion.FeatureHealthStates.HealthyFeatureHealthState,
                    bodies=_FakeCollection([body]),
                    faces=_FakeCollection(),
                )
            return None

    comp = SimpleNamespace(
        parentDesign=SimpleNamespace(timeline=_FakeTimeline()),
        features=SimpleNamespace(filletFeatures=_FilletFeatures()),
    )
    seg = SimpleNamespace(
        labels=np.zeros(1, int),
        surfaces=[Plane(np.zeros(3), np.array([1.0, 0.0, 0.0])), Plane(np.zeros(3), np.array([0.0, 1.0, 0.0]))],
    )
    blends = [
        {'kind': 'fillet', 'faces': [2], 'after': [], 'pieces': [{'sides': ([0], [1]), 'setback': 1.0}]},
        {'kind': 'fillet', 'faces': [3], 'after': [], 'pieces': [{'sides': ([0], [1]), 'setback': 1.0}]},
    ]
    _, refused = convert._blends(comp, body, None, seg, blends, set(), [['fillet_r1'], ['fillet_r1']])
    # Attempt 1 (fail) builds index once; Attempt 2 (succeed) reuses cache & invalidates; Attempt 3 rebuilds once -> 2 calls total, not 3!
    assert index_calls[0] == 2
    assert refused == {1}


def test_fixture_exporter_cleans_up_per_refinement_mesh_and_feature(monkeypatch, tmp_path):
    deleted = []

    class _Deletable:
        def __init__(self, label):
            self.label = label
            self.faceGroups = SimpleNamespace(count=1)

        def deleteMe(self):
            deleted.append(self.label)

    fake_adsk = SimpleNamespace(
        core=SimpleNamespace(DocumentTypes=SimpleNamespace(FusionDesignDocumentType=1)),
        fusion=SimpleNamespace(
            Design=SimpleNamespace(cast=lambda x: x),
            DesignTypes=SimpleNamespace(ParametricDesignType=0),
            DistanceUnits=SimpleNamespace(MillimeterDistanceUnits=0),
        ),
    )
    body = SimpleNamespace(boundingBox='ref_bb')
    base = SimpleNamespace(startEdit=lambda: True, finishEdit=lambda: True, bodies=SimpleNamespace(count=1, item=lambda i: body))
    root = SimpleNamespace(
        features=SimpleNamespace(baseFeatures=SimpleNamespace(add=lambda: base)),
        bRepBodies=SimpleNamespace(add=lambda b, bf: None),
    )
    design = SimpleNamespace(
        designType=0,
        fusionUnitsManager=SimpleNamespace(distanceDisplayUnits=0),
        rootComponent=root,
        exportManager=SimpleNamespace(
            createSTLExportOptions=lambda b, p: SimpleNamespace(meshRefinement=None),
            execute=lambda opts: True,
        ),
    )
    doc = SimpleNamespace(products=SimpleNamespace(itemByProductType=lambda t: design), close=lambda save: None)
    app = SimpleNamespace(documents=SimpleNamespace(add=lambda t: doc))

    monkeypatch.setattr(fixture_exporter, 'adsk', fake_adsk)
    monkeypatch.setattr(fixture_exporter, '_describe_brep', lambda b: {})
    monkeypatch.setattr(fixture_exporter, '_refinements', lambda: [('low', 0), ('high', 2)])
    monkeypatch.setattr(fixture_exporter, '_import_stl_matching', lambda r, stl, bb: (_Deletable('raw_' + os.path.basename(stl)), 'mm'))
    monkeypatch.setattr(
        fixture_exporter,
        '_generate_face_groups',
        lambda r, m: (_Deletable('fg_mesh_' + m.label), _Deletable('fg_feat_' + m.label)),
    )
    monkeypatch.setattr(fixture_exporter, '_describe_mesh', lambda m: {'vertices': [], 'triangles': []})

    fixture_exporter._export_in_throwaway_doc(app, object(), str(tmp_path), {'step_file': 'p.step'})
    assert (tmp_path / 'mesh_low.json').exists()
    assert (tmp_path / 'mesh_high.json').exists()
    assert 'fg_feat_raw_mesh_low.stl' in deleted
    assert 'fg_mesh_raw_mesh_low.stl' in deleted
    assert 'raw_mesh_low.stl' in deleted
    assert 'fg_feat_raw_mesh_high.stl' in deleted


# ---------------------------------------------------------------------------
# 6. Lightweight scaling smoke test (5k-10k tris)
# ---------------------------------------------------------------------------


def test_scaling_smoke_5k_to_10k_tris():
    rng = np.random.default_rng(2026)
    verts, tris = _sphere_mesh(n_lat=71, n_lon=71, radius=20.0)  # 5,041 verts, 9,940 tris
    mesh = Mesh(verts, tris)

    # 1. point_to_triangle_distance (1k pts x 10k tris)
    qpts = verts[rng.choice(len(verts), 1000, replace=False)] + rng.normal(0.0, 0.01, (1000, 3))
    t0 = time.perf_counter()
    d = convert.point_to_triangle_distance(qpts, verts, tris)
    t_p2t = time.perf_counter() - t0
    assert np.isfinite(d).all() and d.max() < 0.1
    assert t_p2t < 0.35, f'p2t(1k x 10k) took {t_p2t * 1000:.1f} ms'

    # 2. _describe_patches (10k tris, 200 patches)
    patch = np.arange(len(tris)) % 200
    t0 = time.perf_counter()
    patches = _describe_patches(mesh, patch, mesh.triangle_normals(), mesh.triangle_areas(), mesh.triangle_centres())
    t_desc = time.perf_counter() - t0
    assert len(patches) == 200
    assert t_desc < 0.15, f'_describe_patches(10k, 200) took {t_desc * 1000:.1f} ms'

    # 3. mirror_plane (5k symmetric verts)
    seg = Segmentation(np.zeros(len(tris), dtype=int), [Cylinder(np.zeros(3), np.array([0.0, 0.0, 1.0]), 20.0)])
    t0 = time.perf_counter()
    mp = mirror_plane(mesh, seg)
    t_mp = time.perf_counter() - t0
    assert mp is not None
    assert t_mp < 1.0, f'mirror_plane(5k verts) took {t_mp * 1000:.1f} ms'

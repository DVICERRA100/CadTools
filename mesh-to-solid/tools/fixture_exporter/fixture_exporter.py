"""Build test fixtures for the fitting core from the STEP files in fixtures/.

Run from Fusion with any document open. For each distinct solid in each fixtures/*.step
(a component placed several times counts once) this writes fixtures/<name>/ containing
(<name> is the STEP file's name, plus _1, _2, ... largest first when the file holds
several solids):

  part.json                 ground-truth B-rep: every face's exact surface and its neighbours
  mesh_<refinement>.stl     the body exported as STL at low / medium / high refinement
  mesh_<refinement>.json    that STL as Fusion re-imports it, with a face-group label per
                            triangle from Generate Face Groups (Accurate)

All lengths in the JSON files are millimetres. The work happens in throwaway documents
that are closed without saving, so no open design is modified.
"""

import json
import os
import re
import shutil
import tempfile
import traceback

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # offline / unit-test environments without Autodesk Fusion
    adsk = None

FORMAT = 'prismatic-fixture/1'
CM_TO_MM = 10.0
STL_SIZE_TOL = 0.05  # allow up to 5% chordal shrinkage on coarse low-refinement STLs
TITLE = 'Fixture exporter'
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
FIXTURES_DIR = os.path.join(REPO_ROOT, 'fixtures')

# Surface attributes to record, by kind: points and lengths are converted to mm,
# directions and angles are stored as-is.
POINT_ATTRS = ('origin',)
VECTOR_ATTRS = ('normal', 'axis', 'majorAxis')
LENGTH_ATTRS = ('radius', 'majorRadius', 'minorRadius')
ANGLE_ATTRS = ('halfAngle',)


def _refinements():
    return [
        ('low', adsk.fusion.MeshRefinementSettings.MeshRefinementLow),
        ('medium', adsk.fusion.MeshRefinementSettings.MeshRefinementMedium),
        ('high', adsk.fusion.MeshRefinementSettings.MeshRefinementHigh),
    ]


def _surface_names():
    return {
        adsk.core.SurfaceTypes.PlaneSurfaceType: 'plane',
        adsk.core.SurfaceTypes.CylinderSurfaceType: 'cylinder',
        adsk.core.SurfaceTypes.ConeSurfaceType: 'cone',
        adsk.core.SurfaceTypes.SphereSurfaceType: 'sphere',
        adsk.core.SurfaceTypes.TorusSurfaceType: 'torus',
        adsk.core.SurfaceTypes.EllipticalCylinderSurfaceType: 'elliptical_cylinder',
        adsk.core.SurfaceTypes.EllipticalConeSurfaceType: 'elliptical_cone',
        adsk.core.SurfaceTypes.NurbsSurfaceType: 'nurbs',
    }


def _surface_classes():
    return {
        adsk.core.SurfaceTypes.PlaneSurfaceType: adsk.core.Plane,
        adsk.core.SurfaceTypes.CylinderSurfaceType: adsk.core.Cylinder,
        adsk.core.SurfaceTypes.ConeSurfaceType: adsk.core.Cone,
        adsk.core.SurfaceTypes.SphereSurfaceType: adsk.core.Sphere,
        adsk.core.SurfaceTypes.TorusSurfaceType: adsk.core.Torus,
        adsk.core.SurfaceTypes.EllipticalCylinderSurfaceType: adsk.core.EllipticalCylinder,
        adsk.core.SurfaceTypes.EllipticalConeSurfaceType: adsk.core.EllipticalCone,
    }


def _unit_probes():
    return (
        (adsk.fusion.MeshUnits.MillimeterMeshUnit, 'mm'),
        (adsk.fusion.MeshUnits.CentimeterMeshUnit, 'cm'),
        (adsk.fusion.MeshUnits.InchMeshUnit, 'in'),
        (adsk.fusion.MeshUnits.MeterMeshUnit, 'm'),
    )


def _slug(text):
    return re.sub(r'[^a-z0-9]+', '_', text.lower()).strip('_') or 'fixture'


def detect_slug_collisions(step_files):
    """Return {slug: [filenames...]} for any slug produced by more than one STEP filename."""
    groups = {}
    for filename in step_files:
        stem = _slug(os.path.splitext(filename)[0])
        groups.setdefault(stem, []).append(filename)
    return {slug: files for slug, files in groups.items() if len(files) > 1}


def assign_fixture_name(base_slug, body_index, body_count, used_names):
    """Choose a collision-free fixture directory name and register it in `used_names`."""
    candidate = base_slug if body_count == 1 else '{}_{}'.format(base_slug, body_index + 1)
    if candidate not in used_names:
        used_names.add(candidate)
        return candidate
    suffix = 2
    while '{}_dup{}'.format(candidate, suffix) in used_names:
        suffix += 1
    unique = '{}_dup{}'.format(candidate, suffix)
    used_names.add(unique)
    return unique


def _atomic_replace_dir(stage_dir, out_dir):
    """Atomically swap `stage_dir` into `out_dir`, restoring any prior `out_dir` on failure."""
    bak_dir = out_dir + '.bak'
    shutil.rmtree(bak_dir, ignore_errors=True)
    had_existing = os.path.exists(out_dir)
    if had_existing:
        os.rename(out_dir, bak_dir)
    try:
        os.rename(stage_dir, out_dir)
    except Exception:
        if had_existing and os.path.exists(bak_dir) and not os.path.exists(out_dir):
            os.rename(bak_dir, out_dir)
        raise
    else:
        if had_existing:
            shutil.rmtree(bak_dir, ignore_errors=True)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    if not os.path.isdir(FIXTURES_DIR):
        ui.messageBox('Fixtures directory does not exist:\n' + FIXTURES_DIR, TITLE)
        return

    step_files = sorted(f for f in os.listdir(FIXTURES_DIR) if f.lower().endswith(('.step', '.stp')))
    if not step_files:
        ui.messageBox('No STEP files found in ' + FIXTURES_DIR, TITLE)
        return

    collisions = detect_slug_collisions(step_files)
    used_names = set()
    summary_lines = []
    log_lines = []
    if collisions:
        for slug, files in sorted(collisions.items()):
            msg = 'Warning: slug collision "{}" for {} (disambiguating output folders)'.format(slug, ', '.join(files))
            summary_lines.append(msg)
            log_lines.append(msg)

    ok_count = 0
    skip_count = 0
    fail_count = 0

    for filename in step_files:
        try:
            bodies = _solids_from_step(app, os.path.join(FIXTURES_DIR, filename))
            if not bodies:
                skip_count += 1
                msg = '{}: no solid bodies, skipped'.format(filename)
                summary_lines.append(msg)
                log_lines.append(msg)
                continue
            stem = _slug(os.path.splitext(filename)[0])
            written = []
            for i, temp in enumerate(bodies):
                name = assign_fixture_name(stem, i, len(bodies), used_names)
                out_dir = os.path.join(FIXTURES_DIR, name)
                stage_dir = tempfile.mkdtemp(prefix=name + '.tmp_', dir=FIXTURES_DIR)
                try:
                    source = {'step_file': filename, 'body_index': i, 'fusion_version': app.version}
                    _export_in_throwaway_doc(app, temp, stage_dir, source)
                    _atomic_replace_dir(stage_dir, out_dir)
                except Exception:
                    shutil.rmtree(stage_dir, ignore_errors=True)
                    raise
                written.append(name)
            ok_count += 1
            msg = '{}: wrote {}'.format(filename, ', '.join(written))
            summary_lines.append(msg)
            log_lines.append(msg)
        except Exception as exc:
            fail_count += 1
            summary_lines.append('{}: FAILED ({})'.format(filename, exc))
            log_lines.append('{}: FAILED\n{}'.format(filename, traceback.format_exc()))

    log_path = os.path.join(FIXTURES_DIR, 'export.log')
    try:
        with open(log_path, 'w') as lf:
            lf.write('\n'.join(log_lines) + '\n')
    except OSError:
        log_path = None

    header = 'Exported {} STEP file(s), {} skipped, {} failed.'.format(ok_count, skip_count, fail_count)
    shown = summary_lines[:20]
    if len(summary_lines) > 20:
        shown.append('... and {} more (see export.log)'.format(len(summary_lines) - 20))
    footer = '\nFull log: {}'.format(log_path) if log_path else ''
    ui.messageBox(header + '\n\n' + '\n'.join(shown) + footer, TITLE)


def _safe_volume(body):
    try:
        return float(body.volume)
    except RuntimeError:
        return -1.0


def _solids_from_step(app, path):
    """Each distinct solid body in a STEP file, largest first, as temporary B-rep copies.

    Bodies are read from components rather than occurrences, so a part placed many times
    (fasteners, inserts) is exported once, in its own coordinates.
    """
    im = app.importManager
    doc = im.importToNewDocument(im.createSTEPImportOptions(path))
    if not doc:
        raise RuntimeError('STEP import failed')
    try:
        design = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
        if design is None:
            raise RuntimeError('Imported STEP document has no Design product')
        bodies = [b for comp in design.allComponents for b in comp.bRepBodies if b.isSolid]
        bodies.sort(key=_safe_volume, reverse=True)
        tbm = adsk.fusion.TemporaryBRepManager.get()
        return [tbm.copy(b) for b in bodies]
    finally:
        try:
            doc.close(False)
        except RuntimeError:
            pass


def _export_in_throwaway_doc(app, temp_body, out_dir, source):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    if not doc:
        raise RuntimeError('Failed to create throwaway document')
    try:
        design = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
        if design is None:
            raise RuntimeError('Throwaway document has no Design product')
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        fum = getattr(design, 'fusionUnitsManager', None)
        if fum is not None:
            fum.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        root = design.rootComponent

        base = root.features.baseFeatures.add()
        editing = False
        try:
            if base.startEdit() is False:
                raise RuntimeError('Failed to start editing base feature')
            editing = True
            root.bRepBodies.add(temp_body, base)
        finally:
            if editing:
                try:
                    base.finishEdit()
                except RuntimeError:
                    pass
        if base.bodies.count == 0:
            raise RuntimeError('Base feature produced no bodies')
        body = base.bodies.item(0)

        _write_json(os.path.join(out_dir, 'part.json'), {
            'format': FORMAT,
            'units': 'mm',
            'source': source,
            'brep': _describe_brep(body),
        })

        ref_bbox = body.boundingBox
        for refinement, setting in _refinements():
            stl = os.path.join(out_dir, 'mesh_{}.stl'.format(refinement))
            opts = design.exportManager.createSTLExportOptions(body, stl)
            opts.meshRefinement = setting
            if not design.exportManager.execute(opts):
                raise RuntimeError('STL export failed for ' + refinement)
            raw_mesh, stl_units = _import_stl_matching(root, stl, ref_bbox)
            fg_feat = None
            mesh = raw_mesh
            try:
                mesh, fg_feat = _generate_face_groups(root, raw_mesh)
                data = _describe_mesh(mesh)
                data.update({
                    'format': FORMAT,
                    'units': 'mm',
                    'refinement': refinement,
                    'stl_units': stl_units,
                    'face_group_method': 'accurate',
                    'source': source,
                })
                _write_json(os.path.join(out_dir, 'mesh_{}.json'.format(refinement)), data)
            finally:
                for entity in (fg_feat, mesh, raw_mesh):
                    if entity is not None and hasattr(entity, 'deleteMe'):
                        try:
                            entity.deleteMe()
                        except RuntimeError:
                            pass
    finally:
        try:
            doc.close(False)
        except RuntimeError:
            pass


def _generate_face_groups(root, mesh):
    features = root.features.meshGenerateFaceGroupsFeatures
    inp = features.createInput(mesh)
    inp.meshGenerateFaceGroupsMethodType = adsk.fusion.MeshGenerateFaceGroupsMethodTypes.AccurateGenerateFaceGroupsType
    feat = features.add(inp)
    if feat and feat.mesh:
        mesh = adsk.fusion.MeshBody.cast(feat.mesh) or mesh
    if mesh.faceGroups.count == 0:
        raise RuntimeError('Generate Face Groups produced no groups')
    return mesh, feat


def _describe_mesh(mesh):
    pm = mesh.mesh
    if pm.quadCount or pm.polygonCount:
        raise RuntimeError('expected a triangle-only mesh')
    tri_ids = pm.triangleFaceGroupTempIds
    if len(tri_ids) != pm.triangleCount:
        raise RuntimeError('face-group ids do not cover every triangle')

    groups = mesh.faceGroups
    label_of = {}
    group_rows = []
    for i in range(groups.count):
        g = groups.item(i)
        label_of[g.tempId] = i
        group_rows.append({'label': i, 'is_planar': g.isPlanar, 'area_mm2': g.area * CM_TO_MM ** 2})

    return {
        # Flat arrays: vertices are x0,y0,z0,x1,...; triangles are i0,j0,k0,i1,...
        'vertices': [c * CM_TO_MM for c in pm.nodeCoordinatesAsDouble],
        'triangles': list(pm.triangleNodeIndices),
        # One label per triangle, indexing into 'groups'; -1 if Fusion left it ungrouped.
        'face_groups': [label_of.get(t, -1) for t in tri_ids],
        'groups': group_rows,
        'closed': mesh.isClosed,
    }


def build_face_neighbours(face_count, edge_face_lists):
    """Build sorted neighbour index lists per face, filtering out seam self-loops (a == b)."""
    neighbours = [set() for _ in range(face_count)]
    for adj in edge_face_lists:
        if len(adj) == 2 and adj[0] != adj[1]:
            neighbours[adj[0]].add(adj[1])
            neighbours[adj[1]].add(adj[0])
    return [sorted(n) for n in neighbours]


def _describe_brep(body):
    body_faces = body.faces
    faces = [body_faces.item(i) for i in range(body_faces.count)]
    index_of = {f.tempId: i for i, f in enumerate(faces)}
    surface_names = _surface_names()
    surface_classes = _surface_classes()

    edges = []
    edge_face_lists = []
    body_edges = body.edges
    for i in range(body_edges.count):
        e = body_edges.item(i)
        e_faces = e.faces
        adj = [index_of[e_faces.item(j).tempId] for j in range(e_faces.count)]
        edge_face_lists.append(adj)
        edges.append({'faces': adj, 'length_mm': e.length * CM_TO_MM})

    neighbours = build_face_neighbours(len(faces), edge_face_lists)

    face_rows = []
    for i, f in enumerate(faces):
        surface = f.geometry
        face_rows.append({
            'index': i,
            'type': surface_names.get(surface.surfaceType, 'other'),
            'area_mm2': f.area * CM_TO_MM ** 2,
            'centroid_mm': _point_mm(f.centroid),
            'params': _surface_params(surface, surface_classes=surface_classes),
            'neighbours': neighbours[i],
        })

    bbox = body.boundingBox
    return {
        'volume_mm3': body.volume * CM_TO_MM ** 3,
        'area_mm2': body.area * CM_TO_MM ** 2,
        'bbox_mm': {'min': _point_mm(bbox.minPoint), 'max': _point_mm(bbox.maxPoint)},
        'faces': face_rows,
        'edges': edges,
    }


def _surface_params(surface, surface_classes=None):
    # face.geometry may come back as the base Surface type; cast to get its attributes.
    classes = _surface_classes() if surface_classes is None else surface_classes
    cast = classes.get(surface.surfaceType)
    if cast:
        surface = cast.cast(surface) or surface
    params = {}
    for attr in POINT_ATTRS:
        if hasattr(surface, attr):
            params[attr + '_mm'] = _point_mm(getattr(surface, attr))
    for attr in VECTOR_ATTRS:
        if hasattr(surface, attr):
            v = getattr(surface, attr)
            params[attr] = [v.x, v.y, v.z]
    for attr in LENGTH_ATTRS:
        if hasattr(surface, attr):
            params[attr + '_mm'] = getattr(surface, attr) * CM_TO_MM
    for attr in ANGLE_ATTRS:
        if hasattr(surface, attr):
            params[attr + '_rad'] = getattr(surface, attr)
    return params


def _point_mm(p):
    return [p.x * CM_TO_MM, p.y * CM_TO_MM, p.z * CM_TO_MM]


def _write_json(path, data):
    with open(path, 'w') as f:
        json.dump(data, f, separators=(',', ':'))


def select_matching_stl_unit(ref_diag, import_fn, unit_probes, tol=STL_SIZE_TOL):
    """Try importing an STL with each (unit_enum, name) probe until its bbox diagonal matches ref_diag.

    Deletes rejected mesh bodies so the throwaway document stays clean.
    import_fn(unit_enum) -> (mesh_obj, mesh_diag)
    """
    if ref_diag <= 0.0:
        raise RuntimeError('Source body has degenerate bounding box diagonal ({})'.format(ref_diag))
    tried = []
    for unit_enum, name in unit_probes:
        mesh, mesh_diag = import_fn(unit_enum)
        ratio = mesh_diag / ref_diag
        if abs(ratio - 1.0) <= tol:
            return mesh, name
        tried.append('{}: size ratio {:.4f}'.format(name, ratio))
        if mesh is not None and hasattr(mesh, 'deleteMe'):
            try:
                mesh.deleteMe()
            except RuntimeError:
                pass
    raise RuntimeError('imported STL does not match the source body size ({})'.format('; '.join(tried)))


def _import_stl_matching(root, path, ref_bbox):
    """Import an STL, choosing the units that make it the same size as ref_bbox.

    STL files carry no units and the exporter's choice isn't exposed in the API, so probe
    mm, cm, in, and m until the bounding-box diagonal matches within STL_SIZE_TOL.
    """
    ref = _diagonal(ref_bbox)

    def _probe(units):
        mesh = root.meshBodies.add(path, units).item(0)
        return mesh, _diagonal(mesh.boundingBox)

    return select_matching_stl_unit(ref, _probe, _unit_probes(), tol=STL_SIZE_TOL)


def _diagonal(bbox):
    return bbox.minPoint.distanceTo(bbox.maxPoint)

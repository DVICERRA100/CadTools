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
import traceback

import adsk.core
import adsk.fusion

FORMAT = 'prismatic-fixture/1'
CM_TO_MM = 10.0
TITLE = 'Fixture exporter'
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
FIXTURES_DIR = os.path.join(REPO_ROOT, 'fixtures')

REFINEMENTS = [
    ('low', adsk.fusion.MeshRefinementSettings.MeshRefinementLow),
    ('medium', adsk.fusion.MeshRefinementSettings.MeshRefinementMedium),
    ('high', adsk.fusion.MeshRefinementSettings.MeshRefinementHigh),
]

SURFACE_NAMES = {
    adsk.core.SurfaceTypes.PlaneSurfaceType: 'plane',
    adsk.core.SurfaceTypes.CylinderSurfaceType: 'cylinder',
    adsk.core.SurfaceTypes.ConeSurfaceType: 'cone',
    adsk.core.SurfaceTypes.SphereSurfaceType: 'sphere',
    adsk.core.SurfaceTypes.TorusSurfaceType: 'torus',
    adsk.core.SurfaceTypes.EllipticalCylinderSurfaceType: 'elliptical_cylinder',
    adsk.core.SurfaceTypes.EllipticalConeSurfaceType: 'elliptical_cone',
    adsk.core.SurfaceTypes.NurbsSurfaceType: 'nurbs',
}

SURFACE_CLASSES = {
    adsk.core.SurfaceTypes.PlaneSurfaceType: adsk.core.Plane,
    adsk.core.SurfaceTypes.CylinderSurfaceType: adsk.core.Cylinder,
    adsk.core.SurfaceTypes.ConeSurfaceType: adsk.core.Cone,
    adsk.core.SurfaceTypes.SphereSurfaceType: adsk.core.Sphere,
    adsk.core.SurfaceTypes.TorusSurfaceType: adsk.core.Torus,
    adsk.core.SurfaceTypes.EllipticalCylinderSurfaceType: adsk.core.EllipticalCylinder,
    adsk.core.SurfaceTypes.EllipticalConeSurfaceType: adsk.core.EllipticalCone,
}

# Surface attributes to record, by kind: points and lengths are converted to mm,
# directions and angles are stored as-is.
POINT_ATTRS = ('origin',)
VECTOR_ATTRS = ('normal', 'axis', 'majorAxis')
LENGTH_ATTRS = ('radius', 'majorRadius', 'minorRadius')
ANGLE_ATTRS = ('halfAngle',)


def run(context):
    app = adsk.core.Application.get()
    ui = app.userInterface
    step_files = sorted(f for f in os.listdir(FIXTURES_DIR) if f.lower().endswith(('.step', '.stp')))
    if not step_files:
        ui.messageBox('No STEP files found in ' + FIXTURES_DIR, TITLE)
        return

    report = []
    for filename in step_files:
        try:
            bodies = _solids_from_step(app, os.path.join(FIXTURES_DIR, filename))
            if not bodies:
                report.append('{}: no solid bodies, skipped'.format(filename))
                continue
            stem = _slug(os.path.splitext(filename)[0])
            for i, temp in enumerate(bodies):
                name = stem if len(bodies) == 1 else '{}_{}'.format(stem, i + 1)
                out_dir = os.path.join(FIXTURES_DIR, name)
                os.makedirs(out_dir, exist_ok=True)
                source = {'step_file': filename, 'body_index': i, 'fusion_version': app.version}
                _export_in_throwaway_doc(app, temp, out_dir, source)
                report.append('{}: wrote {}'.format(filename, name))
        except Exception:
            report.append('{}: FAILED\n{}'.format(filename, traceback.format_exc()))
    ui.messageBox('\n'.join(report), TITLE)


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
        bodies = [b for comp in design.allComponents for b in comp.bRepBodies if b.isSolid]
        bodies.sort(key=lambda b: b.volume, reverse=True)
        tbm = adsk.fusion.TemporaryBRepManager.get()
        return [tbm.copy(b) for b in bodies]
    finally:
        doc.close(False)


def _slug(text):
    return re.sub(r'[^a-z0-9]+', '_', text.lower()).strip('_') or 'fixture'


def _export_in_throwaway_doc(app, temp_body, out_dir, source):
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent

        base = root.features.baseFeatures.add()
        base.startEdit()
        try:
            root.bRepBodies.add(temp_body, base)
        finally:
            base.finishEdit()
        body = base.bodies.item(0)

        _write_json(os.path.join(out_dir, 'part.json'), {
            'format': FORMAT,
            'units': 'mm',
            'source': source,
            'brep': _describe_brep(body),
        })

        for refinement, setting in REFINEMENTS:
            stl = os.path.join(out_dir, 'mesh_{}.stl'.format(refinement))
            opts = design.exportManager.createSTLExportOptions(body, stl)
            opts.meshRefinement = setting
            if not design.exportManager.execute(opts):
                raise RuntimeError('STL export failed for ' + refinement)
            mesh, stl_units = _import_stl_matching(root, stl, body.boundingBox)
            mesh = _generate_face_groups(root, mesh)
            data = _describe_mesh(mesh)
            data.update({'format': FORMAT, 'units': 'mm', 'refinement': refinement,
                         'stl_units': stl_units, 'face_group_method': 'accurate', 'source': source})
            _write_json(os.path.join(out_dir, 'mesh_{}.json'.format(refinement)), data)
    finally:
        doc.close(False)


def _generate_face_groups(root, mesh):
    features = root.features.meshGenerateFaceGroupsFeatures
    inp = features.createInput(mesh)
    inp.meshGenerateFaceGroupsMethodType = adsk.fusion.MeshGenerateFaceGroupsMethodTypes.AccurateGenerateFaceGroupsType
    feat = features.add(inp)
    if feat and feat.mesh:
        mesh = adsk.fusion.MeshBody.cast(feat.mesh) or mesh
    if mesh.faceGroups.count == 0:
        raise RuntimeError('Generate Face Groups produced no groups')
    return mesh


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


def _describe_brep(body):
    faces = [body.faces.item(i) for i in range(body.faces.count)]
    index_of = {f.tempId: i for i, f in enumerate(faces)}

    edges = []
    neighbours = [set() for _ in faces]
    for i in range(body.edges.count):
        e = body.edges.item(i)
        adj = [index_of[e.faces.item(j).tempId] for j in range(e.faces.count)]
        if len(adj) == 2:
            neighbours[adj[0]].add(adj[1])
            neighbours[adj[1]].add(adj[0])
        edges.append({'faces': adj, 'length_mm': e.length * CM_TO_MM})

    face_rows = []
    for i, f in enumerate(faces):
        surface = f.geometry
        face_rows.append({
            'index': i,
            'type': SURFACE_NAMES.get(surface.surfaceType, 'other'),
            'area_mm2': f.area * CM_TO_MM ** 2,
            'centroid_mm': _point_mm(f.centroid),
            'params': _surface_params(surface),
            'neighbours': sorted(neighbours[i]),
        })

    bbox = body.boundingBox
    return {
        'volume_mm3': body.volume * CM_TO_MM ** 3,
        'area_mm2': body.area * CM_TO_MM ** 2,
        'bbox_mm': {'min': _point_mm(bbox.minPoint), 'max': _point_mm(bbox.maxPoint)},
        'faces': face_rows,
        'edges': edges,
    }


def _surface_params(surface):
    # face.geometry may come back as the base Surface type; cast to get its attributes.
    cast = SURFACE_CLASSES.get(surface.surfaceType)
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


def _import_stl_matching(root, path, ref_bbox):
    """Import an STL, choosing the units that make it the same size as ref_bbox.

    STL files carry no units and the exporter's choice isn't exposed in the API, so try mm
    first and fall back to cm.
    """
    ref = _diagonal(ref_bbox)
    tried = []
    for units, name in ((adsk.fusion.MeshUnits.MillimeterMeshUnit, 'mm'),
                        (adsk.fusion.MeshUnits.CentimeterMeshUnit, 'cm')):
        mesh = root.meshBodies.add(path, units).item(0)
        ratio = _diagonal(mesh.boundingBox) / ref
        if abs(ratio - 1.0) < 1e-3:
            return mesh, name
        tried.append('{}: size ratio {:.4f}'.format(name, ratio))
        mesh.isLightBulbOn = False
    raise RuntimeError('imported STL does not match the source body size ({})'.format('; '.join(tried)))


def _diagonal(bbox):
    return bbox.minPoint.distanceTo(bbox.maxPoint)

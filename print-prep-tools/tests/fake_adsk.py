"""Minimal stand-in for Fusion's adsk modules plus a small assembly model.

Behaviour copied from Fusion (Phase 0 measurements on V4 and scratch designs, Oct 2026):
- body (and bodies-folder) light bulbs live in the owning component: shared by every instance and
  writing them marks the component's document modified;
- occurrence light bulbs are stored per path in the top design;
- root.allOccurrences lists a child before its parent;
- writing an occurrence light bulb while an ancestor is hidden has no effect (forum-reported bug).
"""

import collections
import itertools
import math
import os
import sys
import types

WRITES = []
IPC = collections.Counter()


def reset_ipc():
    IPC.clear()


class _Base:
    isValid = True

    @staticmethod
    def cast(x):
        return x


class EventHandler:
    def __init__(self):
        pass


class FakeEvent:
    def __init__(self):
        self.handlers = []

    def add(self, h):
        self.handlers.append(h)

    def remove(self, h):
        if h in self.handlers:
            self.handlers.remove(h)

    def fire(self, args):
        for h in list(self.handlers):
            h.notify(args)


def _module(name):
    m = types.ModuleType(name)
    sys.modules[name] = m
    return m


adsk = _module('adsk')
core = _module('adsk.core')
fusion = _module('adsk.fusion')
adsk.core, adsk.fusion = core, fusion
adsk.doEvents = lambda: None

for _n in ('CommandCreatedEventHandler', 'CommandEventHandler', 'InputChangedEventHandler',
           'DocumentEventHandler', 'ApplicationEventHandler', 'ApplicationCommandEventHandler',
           'CustomEventHandler'):
    setattr(core, _n, type(_n, (EventHandler,), {}))


class TextCommandPalette(_Base):
    pass


class FloatProperty(_Base):
    def __init__(self, prop_id='', value=0.0, units=''):
        self.id = prop_id
        self.value = value
        self.units = units


core.DialogResults = types.SimpleNamespace(DialogOK=0, DialogCancel=1, DialogYes=2, DialogNo=3)
core.MessageBoxButtonTypes = types.SimpleNamespace(YesNoButtonType=1, OKButtonType=0)
core.MessageBoxIconTypes = types.SimpleNamespace(QuestionIconType=1, InformationIconType=0)
core.DropDownStyles = types.SimpleNamespace(TextListDropDownStyle=0)


class FakeCommand:
    def __init__(self, inputs=None):
        self.execute = FakeEvent()
        self.destroy = FakeEvent()
        self.inputChanged = FakeEvent()
        self.isAutoExecute = False
        self.isExecutedWhenPreEmpted = True
        self.commandInputs = inputs


class FakeCommandDef:
    def __init__(self, cid, name='', tooltip='', resource_folder=''):
        self.id = cid
        self.name = name
        self.tooltip = tooltip
        self.resourceFolder = resource_folder
        self.toolClipFilename = ''
        self.commandCreated = FakeEvent()
        self.deleted = False
        self._owner = None

    def deleteMe(self):
        self.deleted = True
        if self._owner is not None and self in self._owner:
            self._owner.remove(self)

    def execute(self):
        cmd = FakeCommand()
        self.commandCreated.fire(types.SimpleNamespace(command=cmd))
        return cmd


class FakeCommandDefs(list):
    @property
    def count(self):
        return len(self)

    def item(self, i):
        return self[i]

    def itemById(self, cid):
        return next((x for x in self if x.id == cid), None)

    def addButtonDefinition(self, cid, name, tooltip, folder=''):
        d = FakeCommandDef(cid, name, tooltip, folder)
        d._owner = self
        self.append(d)
        return d


class FakeControl:
    def __init__(self, cid, owner):
        self.id = cid
        self._owner = owner
        self.isPromoted = False
        self.isPromotedByDefault = False
        self.deleted = False

    def deleteMe(self):
        self.deleted = True
        if self in self._owner:
            self._owner.remove(self)


class FakeControls(list):
    @property
    def count(self):
        return len(self)

    def itemById(self, cid):
        return next((x for x in self if x.id == cid), None)

    def addCommand(self, cmd_def):
        c = FakeControl(cmd_def.id, self)
        self.append(c)
        return c

    def addSeparator(self, sep_id):
        c = FakeControl(sep_id, self)
        self.append(c)
        return c


class FakePanel:
    def __init__(self, pid, title='', owner=None):
        self.id = pid
        self.title = title
        self.controls = FakeControls()
        self._owner = owner
        self.deleted = False

    def deleteMe(self):
        self.deleted = True
        if self._owner is not None and self in self._owner:
            self._owner.remove(self)


class FakePanels(list):
    def itemById(self, pid):
        return next((x for x in self if x.id == pid), None)

    def add(self, pid, title, *_a):
        p = FakePanel(pid, title, self)
        self.append(p)
        return p


class FakeWorkspace:
    def __init__(self, wid='FusionSolidEnvironment', tab_id='SolidTab'):
        self.id = wid
        self.toolbarPanels = FakePanels()
        tab = types.SimpleNamespace(id=tab_id, toolbarPanels=self.toolbarPanels)
        self.toolbarTabs = FList([tab])


class FakeProgressDialog:
    def __init__(self):
        self.isCancelButtonShown = True
        self.progressValue = 0
        self.maximumValue = 1
        self.message = ''
        self.wasCancelled = False
        self.hidden = False

    def show(self, _title, msg, _min, mx):
        self.message = msg
        self.maximumValue = mx

    def hide(self):
        self.hidden = True


class FakeUI:
    def __init__(self):
        self.commandDefinitions = FakeCommandDefs()
        self.workspaces = FList([FakeWorkspace()])
        self.commandTerminated = FakeEvent()
        self.messages = []
        self.next_dialog_result = core.DialogResults.DialogYes

    class palettes:
        @staticmethod
        def itemById(_id):
            return None

    def messageBox(self, msg, title='', *_a):
        self.messages.append((title, msg))
        return self.next_dialog_result

    def createProgressDialog(self):
        return FakeProgressDialog()


class FakeViewport:
    def __init__(self):
        self.refreshes = 0

    def refresh(self):
        self.refreshes += 1


class Application:
    _app = None
    logged = []

    def __init__(self):
        self.userInterface = FakeUI()
        self.documents = FList()
        self.materialLibraries = FList()
        self.favoriteAppearances = _CountingFList('favoriteAppearances_scans')
        self.isOffLine = False
        self.activeProduct = None
        self.activeDocument = None
        self.activeViewport = FakeViewport()
        self.documentActivated = FakeEvent()
        self.startupCompleted = FakeEvent()
        self.isStartupComplete = True
        self._custom_events = {}
        self.data = types.SimpleNamespace(findFileById=lambda _id: None)

    @classmethod
    def get(cls):
        if cls._app is None:
            cls._app = cls()
        return cls._app

    def registerCustomEvent(self, eid):
        ev = FakeEvent()
        self._custom_events[eid] = ev
        return ev

    def unregisterCustomEvent(self, eid):
        self._custom_events.pop(eid, None)

    def fireCustomEvent(self, eid, info=''):
        ev = self._custom_events.get(eid)
        if ev:
            ev.fire(types.SimpleNamespace(additionalInfo=info))

    @staticmethod
    def log(msg, *a):
        Application.logged.append(msg)


core.Application = Application
core.TextCommandPalette = TextCommandPalette
core.FloatProperty = FloatProperty


class Design(_Base):
    pass


fusion.Design = Design
fusion.DesignTypes = types.SimpleNamespace(ParametricDesignType=0, DirectDesignType=1)
fusion.MeshRefinementSettings = types.SimpleNamespace(MeshRefinementLow=0, MeshRefinementMedium=1,
                                                      MeshRefinementHigh=2)
fusion.CalculationAccuracy = types.SimpleNamespace(LowCalculationAccuracy=0)


# ---------------------------------------------------------------- geometry / transforms

class Point3D:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = float(x), float(y), float(z)


class BoundingBox3D:
    def __init__(self, mn, mx):
        self.minPoint = Point3D(*mn) if not isinstance(mn, Point3D) else mn
        self.maxPoint = Point3D(*mx) if not isinstance(mx, Point3D) else mx


class Matrix3D:
    def __init__(self, arr=None):
        self._m = list(arr) if arr is not None else [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0,
        ]

    @classmethod
    def identity(cls):
        return cls()

    @classmethod
    def translation(cls, tx=0.0, ty=0.0, tz=0.0):
        return cls([
            1.0, 0.0, 0.0, float(tx),
            0.0, 1.0, 0.0, float(ty),
            0.0, 0.0, 1.0, float(tz),
            0.0, 0.0, 0.0, 1.0,
        ])

    @classmethod
    def rot_z(cls, deg, tx=0.0, ty=0.0, tz=0.0):
        r = math.radians(deg)
        c, s = math.cos(r), math.sin(r)
        return cls([
            c, -s, 0.0, float(tx),
            s, c, 0.0, float(ty),
            0.0, 0.0, 1.0, float(tz),
            0.0, 0.0, 0.0, 1.0,
        ])

    def asArray(self):
        return list(self._m)

    def copy(self):
        return Matrix3D(self._m)

    def transformBy(self, other):
        # Fusion Matrix3D.transformBy(M) computes self = M * self
        a = other.asArray()
        b = self._m
        out = [0.0] * 16
        for r in range(4):
            for c in range(4):
                out[r * 4 + c] = sum(a[r * 4 + k] * b[k * 4 + c] for k in range(4))
        self._m = out


# ---------------------------------------------------------------- model

class FList(list):
    @property
    def count(self):
        return len(self)

    def item(self, i):
        return self[i]

    def itemByName(self, name):
        return next((x for x in self if getattr(x, 'name', None) == name), None)

    def itemById(self, item_id):
        return next((x for x in self if getattr(x, 'id', None) == item_id), None)


class _CountingFList(FList):
    def __init__(self, counter_key, items=()):
        super().__init__(items)
        self._counter_key = counter_key

    def itemByName(self, name):
        IPC[self._counter_key] += 1
        return super().itemByName(name)


class DataFile:
    def __init__(self, did):
        self.id = did


class Appearance:
    def __init__(self, name, owner_doc=None):
        self.name = name
        self.owner_doc = owner_doc


class FakeAppearances(FList):
    def __init__(self, doc=None, items=(), fail_cross_doc=False):
        super().__init__(items)
        self.doc = doc
        self.fail_cross_doc = fail_cross_doc

    def addByCopy(self, src, new_name):
        if self.fail_cross_doc and getattr(src, 'owner_doc', None) is not None and src.owner_doc is not self.doc:
            raise RuntimeError('cross-document addByCopy failed')
        a = Appearance(new_name, owner_doc=self.doc)
        self.append(a)
        if self.doc is not None:
            self.doc.touch('appearance')
        return a


class MaterialLibrary:
    def __init__(self, name, appearance_names=(), fresh_proxies=False):
        self.name = name
        self._appearance_names = list(appearance_names)
        self._appearances = FList(Appearance(n, owner_doc=None) for n in appearance_names)
        self.fresh_proxies = fresh_proxies

    @property
    def appearances(self):
        IPC['materialLibraries_scans'] += 1
        if self.fresh_proxies:
            return FList(Appearance(n, owner_doc=None) for n in self._appearance_names)
        return self._appearances


class FakeTimeline:
    def __init__(self, count=5, marker=5):
        self.count = count
        self.markerPosition = marker


class FakeExportOptions:
    def __init__(self, geom, path, utilities=()):
        self.geometry = geom
        self.filename = path
        self.meshRefinement = 2
        self.isOneFilePerBody = False
        self.printUtility = ''
        self.sendToPrintUtility = False
        self.availablePrintUtilities = list(utilities)


class FakeExportManager:
    def __init__(self, handler=None, utilities=('Bambu Studio', 'Custom')):
        self.handler = handler
        self.utilities = list(utilities)
        self.calls = []

    def createC3MFExportOptions(self, geom, path):
        return FakeExportOptions(geom, path, self.utilities)

    def execute(self, opts):
        self.calls.append(opts)
        if self.handler:
            return self.handler(opts)
        if opts.isOneFilePerBody:
            d = os.path.dirname(opts.filename)
            base = os.path.splitext(os.path.basename(opts.filename))[0]
            bodies = list(getattr(opts.geometry, 'bRepBodies', []))
            for b in bodies:
                with open(os.path.join(d, '{}_{}.3mf'.format(base, b.name)), 'wb') as f:
                    f.write(b'3MFDATA')
            return True
        with open(opts.filename, 'wb') as f:
            f.write(b'3MFDATA')
        return True


class Doc:
    _seq = itertools.count(1)

    def __init__(self, name, did=None, unsaved=False):
        self.name = name
        self.dataFile = None if unsaved else DataFile(did or 'urn:test:' + name)
        self.creationId = 'cid-{}'.format(next(self._seq))
        self.isModified = False
        self.isValid = True
        self.design = None
        self._top_level = True
        self.activated = 0
        self.closed = False

    @property
    def documentReferences(self):
        if not self._top_level:
            raise RuntimeError('not top level')
        return FList()

    @property
    def products(self):
        doc = self

        class _Prods:
            def itemByProductType(self, ptype):
                return doc.design if ptype == 'DesignProductType' else None
        return _Prods()

    def activate(self):
        self.activated += 1
        app = Application.get()
        app.activeDocument = self
        app.activeProduct = self.design

    def close(self, _save=False):
        self.closed = True
        self.isValid = False

    def touch(self, what):
        self.isModified = True
        WRITES.append((what, self.name))


class Material:
    def __init__(self, name, density=None, units=''):
        self.name = name
        self.materialProperties = FList()
        if density is not None:
            self.materialProperties.append(FloatProperty('structural_Density', float(density), units=units))


_mats = {}


def mat(name, density=None, units=None):
    m = _mats.get(name)
    if m is None:
        m = Material(name, density=density, units='' if units is None else units)
        _mats[name] = m
    elif density is not None or units is not None:
        prop = m.materialProperties.itemById('structural_Density')
        if prop:
            if density is not None:
                prop.value = float(density)
            if units is not None:
                prop.units = units
        elif density is not None:
            m.materialProperties.append(FloatProperty('structural_Density', float(density),
                                                      units='' if units is None else units))
    return m


class Attribute:
    def __init__(self, coll, group, name, value):
        self.coll, self.groupName, self.name, self.value = coll, group, name, value

    def deleteMe(self):
        if self in self.coll.items:
            self.coll.items.remove(self)


class Attributes:
    def __init__(self):
        self.items = []

    def itemByName(self, group, name):
        return next((a for a in self.items if a.groupName == group and a.name == name), None)

    def add(self, group, name, value):
        a = Attribute(self, group, name, value)
        self.items.append(a)
        return a


class NativeBody:
    nativeObject = None
    assemblyContext = None
    isValid = True

    def __init__(self, comp, name, material, is_solid=True, entity_token=None, mass_kg=None,
                 bounding_box=None, center_of_mass=None):
        self.parentComponent, self.name, self._material = comp, name, mat(material)
        self._on = True
        self.appearance = None
        self.mass_calls = 0
        self.isSolid = is_solid
        self.entityToken = entity_token
        self.mass_kg = mass_kg
        self.boundingBox = bounding_box
        self.center_of_mass = center_of_mass

    @property
    def material(self):
        IPC['material_reads'] += 1
        return self._material

    @material.setter
    def material(self, v):
        self._material = v

    @property
    def isLightBulbOn(self):
        return self._on

    @isLightBulbOn.setter
    def isLightBulbOn(self, v):
        self._on = v
        self.parentComponent.doc.touch('body')

    @property
    def isVisible(self):
        return self._on and self.parentComponent.isBodiesFolderLightBulbOn

    def getPhysicalProperties(self, _acc=0):
        self.mass_calls += 1
        IPC['native_mass_calls'] += 1
        m = self.mass_kg if self.mass_kg is not None else 0.001 * len(self.name)
        if self.center_of_mass is not None:
            cm = self.center_of_mass
            pt = cm if isinstance(cm, Point3D) else Point3D(*cm)
            return types.SimpleNamespace(mass=m, centerOfMass=pt)
        return types.SimpleNamespace(mass=m)


class ProxyBody:
    isValid = True

    def __init__(self, nb, occ):
        self.nativeObject, self.assemblyContext = nb, occ

    name = property(lambda s: s.nativeObject.name)
    material = property(lambda s: s.nativeObject.material)
    appearance = property(lambda s: s.nativeObject.appearance)
    parentComponent = property(lambda s: s.nativeObject.parentComponent)
    isSolid = property(lambda s: s.nativeObject.isSolid)
    entityToken = property(lambda s: s.nativeObject.entityToken)

    @property
    def boundingBox(self):
        per_occ = getattr(self.assemblyContext, 'body_bounding_boxes', None)
        if per_occ and self.nativeObject.name in per_occ:
            return per_occ[self.nativeObject.name]
        return self.nativeObject.boundingBox

    @property
    def isLightBulbOn(self):
        return self.nativeObject.isLightBulbOn

    @isLightBulbOn.setter
    def isLightBulbOn(self, v):
        self.nativeObject.isLightBulbOn = v

    @property
    def isVisible(self):
        return (self.nativeObject.isLightBulbOn and self.parentComponent.isBodiesFolderLightBulbOn
                and self.assemblyContext.isVisible)

    def getPhysicalProperties(self, acc=0):
        IPC['proxy_mass_calls'] += 1
        return self.nativeObject.getPhysicalProperties(acc)


_ids = itertools.count(1)


class Component:
    def __init__(self, name, doc, bodies=(), comp_id=None):
        self.name, self.doc = name, doc
        self.id = comp_id if comp_id is not None else 'comp-{}'.format(next(_ids))
        self.parentDesign = types.SimpleNamespace(parentDocument=doc)
        self._bRepBodies = FList(NativeBody(self, n, m) for n, m in bodies)
        self.occurrences = FList()
        self.defs = []
        self._folder = True
        self.broken = False

    @property
    def bRepBodies(self):
        if self.broken:
            raise RuntimeError('InternalValidationError : occ')
        return self._bRepBodies

    def add(self, comp, n=1):
        self.defs += [comp] * n
        return comp

    @property
    def isBodiesFolderLightBulbOn(self):
        return self._folder

    @isBodiesFolderLightBulbOn.setter
    def isBodiesFolderLightBulbOn(self, v):
        self._folder = v
        self.doc.touch('folder')


class Occurrence:
    appearance = None
    isValid = True

    def __init__(self, design, comp, name, parent):
        self.design, self.component, self.name, self.assemblyContext = design, comp, name, parent
        self.fullPathName = parent.fullPathName + '+' + name if parent else name
        self._on = True
        self._childOccurrences = FList()
        self.transform2 = Matrix3D.identity()
        self.boundingBox = None
        self.body_bounding_boxes = {}
        self.nativeObject = None
        self.ignore_writes = False

    @property
    def childOccurrences(self):
        IPC['occ_childOccurrences'] += 1
        return self._childOccurrences

    @property
    def isLightBulbOn(self):
        return self._on

    @isLightBulbOn.setter
    def isLightBulbOn(self, v):
        if self.ignore_writes:
            return
        p = self.assemblyContext
        if p is not None and not p.isVisible:
            return
        self._on = v
        self.design.doc.touch('occ')

    @property
    def isVisible(self):
        return self._on and (self.assemblyContext is None or self.assemblyContext.isVisible)

    @property
    def bRepBodies(self):
        IPC['occ_bRepBodies'] += 1
        if self.component.broken:
            raise RuntimeError('InternalValidationError : occ')
        return FList(ProxyBody(b, self) for b in self.component._bRepBodies)

    @property
    def isReferencedComponent(self):
        parent = self.assemblyContext.component if self.assemblyContext else self.design.rootComponent
        return self.component.doc is not parent.doc


class Root(Component):
    def __init__(self, design, doc, bodies=()):
        super().__init__('ROOT', doc, bodies)
        self.design = design
        self.occurrences = FList()

    @property
    def allOccurrences(self):
        return FList(self.design.all)


class FakeDesign:
    designType = 0

    def __init__(self, doc, root_bodies=()):
        self.doc = self.parentDocument = doc
        doc.design = self
        self.rootComponent = Root(self, doc, root_bodies)
        self.attributes = Attributes()
        self.appearances = FakeAppearances(doc)
        self.timeline = FakeTimeline()
        self.exportManager = FakeExportManager()
        self.all = []

    def build(self):
        def inst(comp, parent, out):
            n = {}
            for child in comp.defs:
                key = (id(child.doc), child.id)
                n[key] = n.get(key, 0) + 1
                o = Occurrence(self, child, '{}:{}'.format(child.name, n[key]), parent)
                out.append(o)
                inst(child, o, o._childOccurrences)
                self.all.append(o)
        inst(self.rootComponent, None, self.rootComponent.occurrences)
        return self

    def by_path(self):
        return {o.fullPathName: o for o in self.all}


def visibility(design):
    """Every occurrence, body and bodies-folder light bulb, for before/after comparisons."""
    out = {'occ': {o.fullPathName: o._on for o in design.all}, 'body': {}, 'folder': {}}
    comps = [design.rootComponent] + [o.component for o in design.all]
    for c in comps:
        out['folder'][c.id] = c._folder
        for b in c.bRepBodies:
            out['body'][(c.id, b.name)] = b._on
    return out

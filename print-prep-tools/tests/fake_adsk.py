"""Minimal stand-in for Fusion's adsk modules plus a small assembly model.

Behaviour copied from Fusion (Phase 0 measurements on V4 and scratch designs, Oct 2026):
- body (and bodies-folder) light bulbs live in the owning component: shared by every instance and
  writing them marks the component's document modified;
- occurrence light bulbs are stored per path in the top design;
- root.allOccurrences lists a child before its parent;
- writing an occurrence light bulb while an ancestor is hidden has no effect (forum-reported bug).
"""

import itertools
import sys
import types

WRITES = []


class _Base:
    isValid = True

    @staticmethod
    def cast(x):
        return x


class EventHandler:
    def __init__(self):
        pass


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
    pass


class FakeUI:
    class palettes:
        @staticmethod
        def itemById(_id):
            return None


class Application:
    _app = None
    logged = []

    def __init__(self):
        self.userInterface = FakeUI()
        self.documents = FList()
        self.isOffLine = False

    @classmethod
    def get(cls):
        if cls._app is None:
            cls._app = cls()
        return cls._app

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


# ---------------------------------------------------------------- model

class FList(list):
    @property
    def count(self):
        return len(self)

    def item(self, i):
        return self[i]

    def itemByName(self, name):
        return next((x for x in self if x.name == name), None)


class DataFile:
    def __init__(self, did):
        self.id = did


class Doc:
    def __init__(self, name, did=None):
        self.name = name
        self.dataFile = DataFile(did or 'urn:test:' + name)
        self.isModified = False
        self.isValid = True

    def touch(self, what):
        self.isModified = True
        WRITES.append((what, self.name))


class Material:
    def __init__(self, name):
        self.name = name
        self.materialProperties = FList()


_mats = {}


def mat(name):
    return _mats.setdefault(name, Material(name))


class Attribute:
    def __init__(self, coll, group, name, value):
        self.coll, self.groupName, self.name, self.value = coll, group, name, value

    def deleteMe(self):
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

    def __init__(self, comp, name, material):
        self.parentComponent, self.name, self.material = comp, name, mat(material)
        self._on = True
        self.appearance = None
        self.mass_calls = 0

    @property
    def isLightBulbOn(self):
        return self._on

    @isLightBulbOn.setter
    def isLightBulbOn(self, v):
        self._on = v
        self.parentComponent.doc.touch('body')

    def getPhysicalProperties(self, _acc=0):
        self.mass_calls += 1
        return types.SimpleNamespace(mass=0.001 * len(self.name))


class ProxyBody:
    isValid = True

    def __init__(self, nb, occ):
        self.nativeObject, self.assemblyContext = nb, occ

    name = property(lambda s: s.nativeObject.name)
    material = property(lambda s: s.nativeObject.material)
    appearance = property(lambda s: s.nativeObject.appearance)
    parentComponent = property(lambda s: s.nativeObject.parentComponent)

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
        return self.nativeObject.getPhysicalProperties(acc)


_ids = itertools.count(1)


class Component:
    def __init__(self, name, doc, bodies=()):
        self.name, self.doc = name, doc
        self.id = 'comp-{}'.format(next(_ids))
        self.parentDesign = types.SimpleNamespace(parentDocument=doc)
        self.bRepBodies = FList(NativeBody(self, n, m) for n, m in bodies)
        self.defs = []
        self._folder = True
        self.broken = False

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
        self.childOccurrences = FList()

    @property
    def isLightBulbOn(self):
        return self._on

    @isLightBulbOn.setter
    def isLightBulbOn(self, v):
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
        if self.component.broken:
            raise RuntimeError('InternalValidationError : occ')
        return FList(ProxyBody(b, self) for b in self.component.bRepBodies)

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
        self.rootComponent = Root(self, doc, root_bodies)
        self.attributes = Attributes()
        self.all = []

    def build(self):
        def inst(comp, parent, out):
            n = {}
            for child in comp.defs:
                n[child.id] = n.get(child.id, 0) + 1
                o = Occurrence(self, child, '{}:{}'.format(child.name, n[child.id]), parent)
                out.append(o)
                inst(child, o, o.childOccurrences)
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

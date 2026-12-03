"""Dev-only self test (config "dev": true): undo grouping and modified-flag behaviour, on scratch
designs it creates and closes without saving. Never touches other documents."""

import threading
import time
import traceback

import adsk.core
import adsk.fusion

try:
    from . import pp_log as log
    from . import pp_ui as ui
except ImportError:
    import pp_log as log
    import pp_ui as ui

COMMAND = ui.Command(
    'printPrep_selfTest', 'Self Test (dev)', False,
    'Dev only: builds scratch designs to check undo grouping and the modified flag, then closes them '
    'without saving.', False, None)

EVENT_ID = 'printPrep_selfTestStep'
PROBE_ID = 'printPrep_selfTestProbe'
TITLE = ui.TITLE + ' - Self Test'
APP = adsk.core.Application.get()
UI = APP.userInterface
T = {}
HANDLERS = []
EVENTS = []


class _Handler:
    def __init__(self, fn):
        super().__init__()
        self.fn = fn

    def notify(self, args):
        try:
            self.fn(args)
        except Exception:
            fail(traceback.format_exc())


class Custom(_Handler, adsk.core.CustomEventHandler):
    pass


class Terminated(_Handler, adsk.core.ApplicationCommandEventHandler):
    pass


class Created(_Handler, adsk.core.CommandCreatedEventHandler):
    pass


class Execute(_Handler, adsk.core.CommandEventHandler):
    pass


def created(args):
    cmd = ui.new_command(args)
    ui.auto_execute(cmd)
    ui.on(cmd.execute, ui.Event, lambda _a: begin())


def start():
    ev = APP.registerCustomEvent(EVENT_ID)
    h = Custom(step)
    ev.add(h)
    HANDLERS.append(h)
    EVENTS.append((ev, h))
    h = Terminated(terminated)
    UI.commandTerminated.add(h)
    HANDLERS.append(h)
    EVENTS.append((UI.commandTerminated, h))


def stop():
    for ev, h in EVENTS:
        try:
            ev.remove(h)
        except Exception:
            pass
    EVENTS.clear()
    HANDLERS.clear()
    try:
        APP.unregisterCustomEvent(EVENT_ID)
    except Exception:
        pass
    d = UI.commandDefinitions.itemById(PROBE_ID)
    if d:
        d.deleteMe()


def begin():
    """Called from the Self Test command's execute: documents can't be created inside command events."""
    if T.get('stage'):
        log.palette(['Self test already running (stage {})'.format(T['stage'])])
        return
    APP.fireCustomEvent(EVENT_ID, 'start')


def later(seconds, what):
    threading.Timer(seconds, lambda: APP.fireCustomEvent(EVENT_ID, what)).start()


def res(label, value):
    T['lines'].append('{}: {}'.format(label, value))


def design(doc):
    return adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))


def box(x):
    obb = adsk.core.OrientedBoundingBox3D.create(adsk.core.Point3D.create(x, 0, 0), adsk.core.Vector3D.create(1, 0, 0),
                                                 adsk.core.Vector3D.create(0, 1, 0), 1, 1, 1)
    return adsk.fusion.TemporaryBRepManager.get().createBox(obb)


def move(x):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(x, 0, 0)
    return m


def by_path(doc):
    occs = design(doc).rootComponent.allOccurrences
    return {occs.item(i).fullPathName: occs.item(i) for i in range(occs.count)}


def bulbs(doc):
    by = by_path(doc)
    return {'PP_Part:2': by['PP_Part:2'].isLightBulbOn, 'PP_Part:3': by['PP_Part:3'].isLightBulbOn,
            'BodyB': by['PP_Part:1'].bRepBodies.itemByName('BodyB').isLightBulbOn}


def step(args):
    what = args.additionalInfo
    if what == 'start':
        do_start()
    elif what == 'check':
        do_check()


def do_start():
    T.clear()
    T.update(stage='start', lines=[], prev=APP.activeDocument, docs=[], t0=time.time())
    a = APP.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    T['docs'].append(a)
    res('fresh design isModified', a.isModified)
    root = design(a).rootComponent
    root.isOriginFolderLightBulbOn = not root.isOriginFolderLightBulbOn
    res('after a visibility-only change (origin folder light bulb)', a.isModified)
    b = APP.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    T['docs'].append(b)
    design(b).attributes.add('PrintPrepSelfTest', 'probe', '1')
    res('fresh design after attributes.add only', b.isModified)
    b.close(False)
    T['docs'].remove(b)
    a.activate()

    des = design(a)
    des.designType = adsk.fusion.DesignTypes.DirectDesignType
    o1 = root.occurrences.addNewComponent(move(0))
    part = o1.component
    part.name = 'PP_Part'
    part.bRepBodies.add(box(0)).name = 'BodyA'
    part.bRepBodies.add(box(2)).name = 'BodyB'
    root.occurrences.addExistingComponent(part, move(10))
    root.occurrences.addExistingComponent(part, move(20))
    s1 = root.occurrences.addNewComponent(move(40))
    s1.component.name = 'PP_Sub'
    s1.component.occurrences.addExistingComponent(part, move(0))
    root.occurrences.addExistingComponent(s1.component, move(60))
    by = by_path(a)
    na, nb = by['PP_Sub:1+PP_Part:4'], by['PP_Sub:2+PP_Part:4']
    na.isLightBulbOn = False
    res('nested occurrence light bulb per path (other instance stays on)', nb.isLightBulbOn)
    na.isLightBulbOn = True
    ba = by['PP_Part:1'].bRepBodies.itemByName('BodyA')
    ba.isLightBulbOn = False
    res('body light bulb shared by instances (other instance also off)',
        not by['PP_Part:2'].bRepBodies.itemByName('BodyA').isLightBulbOn)
    ba.isLightBulbOn = True
    t = time.perf_counter()
    for k in range(50):
        by['PP_Part:1'].isLightBulbOn = (k % 2 == 1)
    res('occurrence light bulb write outside a command', '{:.2f} ms'.format((time.perf_counter() - t) * 20))
    T['occ_count'] = len(by)

    old = UI.commandDefinitions.itemById(PROBE_ID)
    if old:
        old.deleteMe()
    d = UI.commandDefinitions.addButtonDefinition(PROBE_ID, 'Print Prep Tools self-test probe', 'temporary')
    h = Created(probe_created)
    d.commandCreated.add(h)
    HANDLERS.append(h)
    T['stage'] = 'probe'
    d.execute()


def probe_created(args):
    cmd = args.command
    cmd.isAutoExecute = True
    h = Execute(probe_execute)
    cmd.execute.add(h)
    HANDLERS.append(h)


def probe_execute(_args):
    by = by_path(T['docs'][0])
    t = time.perf_counter()
    for k in range(50):
        by['PP_Part:1'].isLightBulbOn = (k % 2 == 1)
    res('occurrence light bulb write inside a command', '{:.2f} ms'.format((time.perf_counter() - t) * 20))
    by['PP_Part:2'].isLightBulbOn = False
    by['PP_Part:3'].isLightBulbOn = False
    by['PP_Part:1'].bRepBodies.itemByName('BodyB').isLightBulbOn = False
    T['probe_ran'] = True


def terminated(args):
    if args.commandId == PROBE_ID and T.get('stage') == 'probe':
        T['stage'] = 'undo'
        later(0.5, 'check')
    elif args.commandId == 'UndoCommand' and T.get('stage') == 'undoing':
        T['undo_done'] = True


def do_check():
    a = T['docs'][0]
    if T['stage'] == 'undo':
        res('probe command ran (3 visibility changes in one execute)', bool(T.get('probe_ran')))
        res('state after probe', bulbs(a))
        undo = UI.commandDefinitions.itemById('UndoCommand')
        if not undo:
            res('UndoCommand', 'not found - undo grouping not tested')
            return finish()
        T.update(stage='undoing', undo_t=time.time())
        undo.execute()
        later(1.0, 'check')
        return
    if T['stage'] == 'undoing':
        if not T.get('undo_done') and time.time() - T['undo_t'] < 10:
            later(1.0, 'check')
            return
        after = bulbs(a)
        res('state after one Undo', after)
        res('occurrences unchanged by Undo', len(by_path(a)) == T['occ_count'])
        verdict = ('GROUPED: one Undo reverted all three changes' if all(after.values())
                   else 'NOT GROUPED: one Undo reverted only some changes' if any(after.values())
                   else 'Undo did not revert visibility (not undoable, or Undo did not run)')
        res('undo grouping', verdict)
        finish()


def finish():
    for d in list(T.get('docs', [])):
        try:
            if d.isValid and d.dataFile is None:
                d.close(False)
        except Exception:
            pass
    prev = T.get('prev')
    if prev and prev.isValid:
        prev.activate()
    d = UI.commandDefinitions.itemById(PROBE_ID)
    if d:
        d.deleteMe()
    lines = T.get('lines', [])
    T.clear()
    log.palette(['Self test:'] + ['   ' + x for x in lines])
    UI.messageBox('\n'.join(lines), TITLE)


def fail(tb):
    log.error('self test failed\n' + tb)
    T.setdefault('lines', []).append('FAILED: ' + tb.strip().splitlines()[-1])
    try:
        finish()
    except Exception:
        log.error(traceback.format_exc())

"""Fusion UI plumbing shared by every feature: event handlers, settings, busy guard, progress, icons."""

import collections
import os
import traceback

import adsk.core
import adsk.fusion

try:
    from . import pp_log as log
    from . import pp_visibility as vis
except ImportError:
    import pp_log as log
    import pp_visibility as vis

HERE = os.path.dirname(os.path.abspath(__file__))
TITLE = 'Print Prep Tools'
PROGRESS_MIN = 150

APP = adsk.core.Application.get()
UI = APP.userInterface
CFG = {}
ST = {}
STATE = {'busy': False}
CMD_HANDLERS = []

# A feature's toolbar button. toggle: the icon swaps between resources/<id>/off and /on.
# promoted: shown on the toolbar, not only in the panel drop-down. separator: id of a separator placed before it.
Command = collections.namedtuple('Command', 'id name toggle tooltip promoted separator')


def fail():
    tb = traceback.format_exc()
    log.error(tb)
    UI.messageBox('{} failed: {}\n\nFull traceback in the Text Commands palette and in\n{}'.format(
        TITLE, tb.strip().splitlines()[-1], log.log_path()), TITLE)
    log.palette(tb.strip().splitlines())


def active_design():
    return adsk.fusion.Design.cast(APP.activeProduct)


def need_design():
    des = active_design()
    if not des:
        UI.messageBox('Activate a Fusion design first.', TITLE)
    return des


def auto_execute(cmd):
    try:
        cmd.isAutoExecute = True
    except Exception:
        pass


class _Handler:
    quiet = False

    def __init__(self, fn):
        super().__init__()
        self.fn = fn

    def notify(self, args):
        try:
            self.fn(args)
        except Exception:
            STATE['busy'] = False
            if not self.quiet:
                fail()
                return
            try:
                log.error(traceback.format_exc())
                adsk.core.Application.log(log.PREFIX + traceback.format_exc())
            except Exception:
                pass


class Created(_Handler, adsk.core.CommandCreatedEventHandler):
    pass


class Event(_Handler, adsk.core.CommandEventHandler):
    pass


class Changed(_Handler, adsk.core.InputChangedEventHandler):
    pass


class DocEvent(_Handler, adsk.core.DocumentEventHandler):
    # Background event: a modal dialog here blocks the whole Fusion API.
    quiet = True


class AppEvent(_Handler, adsk.core.ApplicationEventHandler):
    quiet = True


class Custom(_Handler, adsk.core.CustomEventHandler):
    pass


def on(event, cls, fn, store=CMD_HANDLERS):
    h = cls(fn)
    event.add(h)
    store.append(h)
    return h


def new_command(args):
    CMD_HANDLERS.clear()
    return args.command


def busy(cmd):
    """True (and the command is turned into a no-op) while another operation runs."""
    if STATE['busy']:
        auto_execute(cmd)
        log.palette(['Busy with another {} operation; try again when it finishes.'.format(TITLE)])
    return STATE['busy']


def progress_dialog(title, total):
    prog = UI.createProgressDialog()
    prog.isCancelButtonShown = True
    prog.show(TITLE, title + ' %v of %m', 0, max(total, 1))
    return prog


def ticker(prog, label=''):
    def tick(i, total_or_label=None):
        prog.progressValue = i
        if label and isinstance(total_or_label, str):
            prog.message = label + ' %v of %m: ' + total_or_label
        adsk.doEvents()
        return not prog.wasCancelled
    return tick


def run_changes(changes, what):
    """Light bulb changes, with a cancellable progress dialog when there are many."""
    if len(changes) < PROGRESS_MIN:
        return vis.apply(changes)
    prog = progress_dialog(what, len(changes))
    try:
        return vis.apply(changes, ticker(prog))
    finally:
        prog.hide()


def icon_folder(cmd_id, on=None):
    path = os.path.join(HERE, 'resources', cmd_id)
    return path if on is None else os.path.join(path, 'on' if on else 'off')


def set_checked(cmd_id, value):
    # Toggles are buttons, not checkboxes (checkbox controls can't show an icon): the state
    # is shown by swapping between the off/on icon folders.
    d = UI.commandDefinitions.itemById(cmd_id)
    folder = icon_folder(cmd_id, value)
    if d and d.resourceFolder != folder:
        d.resourceFolder = folder

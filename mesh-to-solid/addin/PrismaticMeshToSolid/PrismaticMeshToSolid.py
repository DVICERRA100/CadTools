"""Fusion add-in: adds "Mesh to Solid (Prismatic)" under Utilities > Add-Ins."""

import importlib.util
import os
import sys
import traceback

try:
    import adsk.core
    import adsk.fusion
except ImportError:  # offline / unit-test environments without Autodesk Fusion
    adsk = None

HERE = os.path.dirname(os.path.realpath(__file__))
LIB_DIR = os.path.join(HERE, 'lib')
CORE_SRC = os.path.normpath(os.path.join(HERE, '..', '..', 'core', 'src'))
CONVERT_PATH = os.path.join(HERE, 'convert.py')
CONVERT_MODULE_NAME = 'prismatic_mesh_to_solid._convert'

CMD_ID = 'prismaticMeshToSolid'
CMD_NAME = 'Mesh to Solid (Prismatic)'
PANEL_ID = 'SolidScriptsAddinsPanel'

_handlers = []  # Fusion only holds weak references to event handlers
_running = False
_convert_module = None


def _ensure_paths():
    for path in (LIB_DIR, CORE_SRC):
        if os.path.isdir(path) and path not in sys.path:
            sys.path.insert(0, path)


def _load_convert():
    """Lazily verify dependencies and load convert.py under a unique module name."""
    global _convert_module
    if _convert_module is not None:
        return _convert_module

    _ensure_paths()
    py_ver = '{}.{}'.format(sys.version_info.major, sys.version_info.minor)
    try:
        import numpy  # noqa: F401
    except Exception as exc:
        raise RuntimeError(
            'NumPy could not be imported for Fusion Python {} ({}).\n'
            'Run: python3 tools/vendor_numpy.py --python-version {}\n'
            'Expected vendored package in: {}'.format(py_ver, exc, py_ver, LIB_DIR)
        ) from exc

    try:
        import prismatic  # noqa: F401
    except Exception as exc:
        raise RuntimeError(
            'The prismatic core package could not be imported ({}).\n'
            'Expected source directory at: {}'.format(exc, CORE_SRC)
        ) from exc

    existing = sys.modules.get(CONVERT_MODULE_NAME)
    if existing is not None:
        _convert_module = existing
        return existing

    spec = importlib.util.spec_from_file_location(CONVERT_MODULE_NAME, CONVERT_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError('Could not load converter module from {}'.format(CONVERT_PATH))
    module = importlib.util.module_from_spec(spec)
    sys.modules[CONVERT_MODULE_NAME] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(CONVERT_MODULE_NAME, None)
        raise
    _convert_module = module
    return module


def run(context):
    ui = adsk.core.Application.get().userInterface
    try:
        _load_convert()
        panel = ui.allToolbarPanels.itemById(PANEL_ID)
        if panel is None:
            ui.messageBox('Toolbar panel "{}" was not found.'.format(PANEL_ID), CMD_NAME)
            return
        stale_control = panel.controls.itemById(CMD_ID)
        if stale_control:
            stale_control.deleteMe()
        stale_def = ui.commandDefinitions.itemById(CMD_ID)
        if stale_def:
            stale_def.deleteMe()
        cmd_def = ui.commandDefinitions.addButtonDefinition(
            CMD_ID,
            CMD_NAME,
            'Convert a mesh of a CAD part into an exact solid.',
            '',
        )
        on_created = _CommandCreated()
        cmd_def.commandCreated.add(on_created)
        _handlers.append(on_created)
        panel.controls.addCommand(cmd_def)
    except RuntimeError as exc:
        ui.messageBox(str(exc), CMD_NAME)
    except Exception:
        ui.messageBox('Failed to start:\n' + traceback.format_exc(), CMD_NAME)


def stop(context):
    global _convert_module
    ui = adsk.core.Application.get().userInterface
    try:
        panel = ui.allToolbarPanels.itemById(PANEL_ID)
        if panel is not None:
            control = panel.controls.itemById(CMD_ID)
            if control:
                control.deleteMe()
    except Exception:
        pass
    try:
        cmd_def = ui.commandDefinitions.itemById(CMD_ID)
        if cmd_def:
            cmd_def.deleteMe()
    except Exception:
        pass
    _handlers.clear()
    _convert_module = None
    sys.modules.pop(CONVERT_MODULE_NAME, None)


_CreatedBase = adsk.core.CommandCreatedEventHandler if adsk is not None else object
_CommandBase = adsk.core.CommandEventHandler if adsk is not None else object


class _CommandCreated(_CreatedBase):
    def notify(self, args):
        cmd = args.command
        sel = cmd.commandInputs.addSelectionInput('mesh', 'Mesh', 'Select the mesh body to convert')
        sel.addSelectionFilter('MeshBodies')
        sel.setSelectionLimits(1, 1)
        on_execute = _CommandExecute()
        cmd.execute.add(on_execute)
        on_destroy = _CommandDestroy([on_execute])
        on_destroy.owned.append(on_destroy)
        cmd.destroy.add(on_destroy)
        _handlers.extend(on_destroy.owned)


class _CommandDestroy(_CommandBase):
    def __init__(self, owned):
        if _CommandBase is not object:
            super().__init__()
        self.owned = list(owned)

    def notify(self, args):
        for handler in self.owned:
            try:
                _handlers.remove(handler)
            except ValueError:
                pass
        self.owned.clear()


class _CommandExecute(_CommandBase):
    def notify(self, args):
        global _running
        ui = adsk.core.Application.get().userInterface
        if _running:
            ui.messageBox('A conversion is already in progress.', CMD_NAME)
            return
        _running = True
        try:
            sel = args.command.commandInputs.itemById('mesh')
            if sel is None or sel.selectionCount != 1:
                ui.messageBox('Please select a single mesh body to convert.', CMD_NAME)
                return
            entity = sel.selection(0).entity
            mesh_body = adsk.fusion.MeshBody.cast(entity)
            if mesh_body is None:
                ui.messageBox('The selected object is not a valid mesh body.', CMD_NAME)
                return
            conv = _load_convert()
            ui.messageBox(conv.convert(mesh_body), CMD_NAME)
        except RuntimeError as exc:
            ui.messageBox('Conversion failed:\n' + str(exc), CMD_NAME)
        except Exception:
            ui.messageBox('Conversion failed:\n' + traceback.format_exc(), CMD_NAME)
        finally:
            _running = False

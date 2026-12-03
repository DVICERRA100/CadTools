"""Fusion add-in: adds "Mesh to Solid (Prismatic)" under Utilities > Add-Ins."""

import os
import sys
import traceback

import adsk.core
import adsk.fusion

# numpy lives in lib/ (see tools/vendor_numpy.py); the fitting core is the repo's
# core/src during development.
HERE = os.path.dirname(os.path.realpath(__file__))
for path in (HERE, os.path.join(HERE, 'lib'), os.path.normpath(os.path.join(HERE, '..', '..', 'core', 'src'))):
    if os.path.isdir(path) and path not in sys.path:
        sys.path.insert(0, path)

import convert  # noqa: E402  (needs the paths above)

CMD_ID = 'prismaticMeshToSolid'
CMD_NAME = 'Mesh to Solid (Prismatic)'
PANEL_ID = 'SolidScriptsAddinsPanel'

_handlers = []  # Fusion only holds weak references to event handlers


def run(context):
    ui = adsk.core.Application.get().userInterface
    try:
        cmd_def = ui.commandDefinitions.itemById(CMD_ID) or ui.commandDefinitions.addButtonDefinition(
            CMD_ID, CMD_NAME, 'Convert a mesh of a CAD part into an exact solid.', '')
        on_created = _CommandCreated()
        cmd_def.commandCreated.add(on_created)
        _handlers.append(on_created)
        ui.allToolbarPanels.itemById(PANEL_ID).controls.addCommand(cmd_def)
    except Exception:
        ui.messageBox('Failed to start:\n' + traceback.format_exc(), CMD_NAME)


def stop(context):
    ui = adsk.core.Application.get().userInterface
    control = ui.allToolbarPanels.itemById(PANEL_ID).controls.itemById(CMD_ID)
    if control:
        control.deleteMe()
    cmd_def = ui.commandDefinitions.itemById(CMD_ID)
    if cmd_def:
        cmd_def.deleteMe()
    _handlers.clear()


class _CommandCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        cmd = args.command
        sel = cmd.commandInputs.addSelectionInput('mesh', 'Mesh', 'Select the mesh body to convert')
        sel.addSelectionFilter('MeshBodies')
        sel.setSelectionLimits(1, 1)
        on_execute = _CommandExecute()
        cmd.execute.add(on_execute)
        _handlers.append(on_execute)


class _CommandExecute(adsk.core.CommandEventHandler):
    def notify(self, args):
        ui = adsk.core.Application.get().userInterface
        try:
            entity = args.command.commandInputs.itemById('mesh').selection(0).entity
            ui.messageBox(convert.convert(adsk.fusion.MeshBody.cast(entity)), CMD_NAME)
        except Exception:
            ui.messageBox('Conversion failed:\n' + traceback.format_exc(), CMD_NAME)

# Print Prep Tools

Fusion add-in with helpers for getting printed parts out of an assembly.

## Setup

1. Clone this repository and `cd print-prep-tools` (the commands below run from there).
2. Link the `PrintPrepTools` folder into Fusion's add-ins folder, so a `git pull` is picked up on
   the next add-in restart (macOS):

   ```bash
   ln -s "$(pwd)/PrintPrepTools" "$HOME/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/PrintPrepTools"
   ```

   Or, in Fusion: **Utilities → Add-Ins → Scripts and Add-Ins** (Shift+S), open the **Add-Ins** tab,
   click **+** and pick the `PrintPrepTools` folder.
3. Select **PrintPrepTools** in the Add-Ins list and click **Run** (tick **Run on Startup** to keep
   it).

### Upgrading from Cricket Tools

Stop and remove the old **CricketTools** add-in first (delete its link in the AddIns folder), then
install as above. On first run the old settings and isolation snapshots are copied from
`~/Library/Application Support/CricketTools`, and designs still isolated by Cricket Tools v1.0
restore normally. Toolbar buttons get new IDs, so re-pin any you had customised.

## Use

The commands live in the Design workspace under the **Print Prep Tools** panel:

| Command | What it does |
| --- | --- |
| Isolate Prints | Toggle: show only bodies with a printed material; toggle off to restore the previous visibility. |
| Show Placeholders | Toggle: show or hide placeholder bodies (massless FOV references, Air, name patterns). |
| Paint Prints White | Gives printed bodies the configured appearance. Shows the plan first. |
| Export Prints (3MF) | One 3MF per unique printed body to a folder, optionally handed to a print utility (e.g. Bambu Studio). |
| Mirror Check | Read-only report comparing an assembly with its mirror: bodies, materials, appearances, mass, placement. |

No command ever saves a design. Linked source documents are only edited after you confirm the list,
and are left unsaved.

![Icons](docs/icon_preview.png)

## Configuration

`PrintPrepTools/config.json` holds the settings; the add-in never writes to it. It is the only place
project-specific names live, so adapting the tools to another project means editing this file.

- `features`: switch each command on or off (`isolate_prints`, `placeholders`, `paint_white`,
  `export_3mf`, `mirror_check`). Missing switches default to on.
- `printed_materials`: material names that count as printed parts.
- `appearance` / `appearance_fallback`: appearance applied by Paint Prints White.
- `placeholder`: materials, max density and name patterns that mark placeholder bodies.
- `mirror`: `original` and `mirror` occurrence names, the name suffixes to `strip` when matching
  components, and tolerances for Mirror Check.
- `export`: defaults for the export dialog (last-used values are remembered separately).
- `isolate_linked_bodies`: let Isolate/Placeholders write body light bulbs inside linked components
  (this marks their source documents modified).
- `dev`: `true` adds a **Self Test** command that checks undo grouping on scratch designs.

Runtime files (outside the design):

| File | Purpose |
| --- | --- |
| `~/Library/Application Support/PrintPrepTools/state.json` | Last-used export settings |
| `~/Library/Application Support/PrintPrepTools/state/<document id>.json` | What Isolate changed, used to restore |
| `~/Library/Logs/PrintPrepTools/print_prep_tools.log` | Log with timings (rotates at 1 MB) |

On Windows these are under `%APPDATA%\PrintPrepTools` and `%LOCALAPPDATA%\PrintPrepTools\logs`.

## Development

Toolbar icons and tool clips in `PrintPrepTools/resources` are generated:

```bash
python3 -m pip install pillow
python3 tools/make_icons.py
```

### Adding a feature

Create `feature_<name>.py` with a `COMMAND = pp_ui.Command(...)` and a `created(args)` handler
(toggles also need `sync()`; features with their own events can add `start()` / `stop()`), add it to
`FEATURES` in `PrintPrepTools.py`, add its switch under `features` in `config.json`, and add its
icon to `tools/make_icons.py`.

## Tests

Tests run without Fusion, against a fake `adsk` module:

```bash
python3 -m unittest discover -s tests -v
```

## Layout

| Path | What |
| --- | --- |
| `PrintPrepTools/` | The add-in (link this folder into Fusion). |
| `PrintPrepTools/PrintPrepTools.py` | Entry point: builds the panel from the enabled features. |
| `PrintPrepTools/feature_isolate.py` | Isolate Prints. |
| `PrintPrepTools/feature_placeholders.py` | Show Placeholders. |
| `PrintPrepTools/feature_paint_white.py` | Paint Prints White. |
| `PrintPrepTools/feature_export_3mf.py` | Export Prints (3MF). |
| `PrintPrepTools/feature_mirror_check.py` | Mirror Check. |
| `PrintPrepTools/pp_core.py` | Settings, documents, occurrences, body scan. |
| `PrintPrepTools/pp_visibility.py` | Light bulb changes shared by the visibility features. |
| `PrintPrepTools/pp_ui.py` | Event handlers, busy guard, progress dialogs, toggle icons. |
| `PrintPrepTools/pp_log.py` | Logging and timers. |
| `PrintPrepTools/pp_selftest.py` | Dev-only self test. |
| `PrintPrepTools/config.json` | Settings. |
| `PrintPrepTools/resources/` | Icons. |
| `tests/` | Unit tests with a fake `adsk` module. |
| `tools/make_icons.py` | Icon generator. |

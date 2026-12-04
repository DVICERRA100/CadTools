# Print Prep Tools

Autodesk Fusion add-in that takes the repetitive clicks out of checking, isolating, colouring, and exporting 3D-printed parts from multi-level mechanical assemblies.

Every command is built to be **safe by default**: no command ever saves a design, and linked source documents are left untouched unless you explicitly confirm editing them.

![Icons](docs/icon_preview.png)

## Workflow at a Glance

```mermaid
flowchart LR
    A["1. Mirror Check<br/>Verify L/R bodies, mass<br/>and placement"] --> B["2. Show Placeholders<br/>Inspect FOV cones, Air,<br/>and keepouts"]
    B --> C["3. Isolate Prints<br/>Hide non-printed parts<br/>and hardware"]
    C --> D["4. Paint Prints White<br/>Apply flat white appearance<br/>for clean renders & review"]
    D --> E["5. Export Prints (3MF)<br/>One 3MF per unique<br/>printed body"]
    E --> F["Slicer<br/>e.g. Bambu Studio<br/>single-launch hand-off"]
```

## What Gets Modified? (Safety Model)

```mermaid
flowchart TD
    Cmd["Print Prep Tools Command"] --> Active["Active Assembly Document<br/>(never auto-saved)"]
    Cmd --> Disk["External App Data Folder<br/>state.json + snapshots"]
    Cmd --> Linked["Linked Source Documents<br/>(external components)"]

    Active -->|"Isolate / Placeholders"| OccBulbs["Occurrence light bulbs<br/>stored per path in active assembly"]
    Active -->|"Paint Prints White"| LocalBodies["Local printed bodies<br/>appearance updated"]
    Active -->|"Mirror Check / Export 3MF"| ReadOnly["Read-only inspection<br/>(writes 3MF files to disk only)"]

    Disk -->|"Saved cloud docs"| SnapFile["state/<prefix>_<sha256[:12]>.json<br/>exact rollback snapshot"]
    Disk -->|"Unsaved Untitled docs"| MemSnap["In-memory snapshot only<br/>isolated per tab creationId"]

    Linked -->|"Default behaviour"| Clean["Untouched & clean<br/>(never marked modified)"]
    Linked -->|"Paint White after Yes prompt"| OpenUnsaved["Opened in own tab,<br/>painted, left UNSAVED"]
    Linked -->|"Only if isolate_linked_bodies: true"| LinkedBulbs["Body / folder light bulbs<br/>written inside linked doc"]
```

## Commands & Toolbar Placement

All commands live in the **Design** workspace → **SOLID** tab → **Print Prep Tools** panel, grouped by divider:

| Group | Command | Toolbar | What it does |
| --- | --- | --- | --- |
| View toggles | **Isolate Prints** | Promoted toggle | Shows only bodies with a configured printed material; click again to restore the exact previous visibility. Highlighted icon = isolated. |
| View toggles | **Show Placeholders** | Promoted toggle | Toggles placeholder bodies (massless FOV references, Air, name patterns, low-density bodies). Highlighted icon = shown. |
| Print prep | **Paint Prints White** | Promoted button | Applies the configured appearance to printed bodies (native component bodies, not occurrence overrides). Shows a plan dialog first; edits linked sources only after confirmation. |
| Print prep | **Export Prints (3MF)** | Promoted button | Exports one `.3mf` per unique printed body to a chosen folder, with optional one-shot hand-off to your slicer. |
| Checks | **Mirror Check** | Panel drop-down | Read-only report comparing an assembly with its mirrored copy: component/body counts, materials, appearances, per-component mass, in-assembly drift, and mirrored placement/orientation. |

> **Finding Mirror Check:** Because **Mirror Check** is an occasional verification tool, it is placed inside the **Print Prep Tools** panel drop-down menu (below the second divider) rather than pinned to the main toolbar strip. You can pin it to the toolbar from the three-dot menu on the command if you run it frequently.

## Setup

1. Clone this repository and `cd print-prep-tools`.
2. Link the `PrintPrepTools` folder into Fusion's `AddIns` directory so `git pull` updates take effect on the next add-in restart:

   **macOS (Terminal):**
   ```bash
   ln -s "$(pwd)/PrintPrepTools" "$HOME/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/PrintPrepTools"
   ```

   **Windows (PowerShell — creates a directory junction, no admin required):**
   ```powershell
   cmd /c mklink /J "$env:APPDATA\Autodesk\Autodesk Fusion 360\API\AddIns\PrintPrepTools" "$PWD\PrintPrepTools"
   ```

   Or, in Fusion on either OS: **Utilities → Add-Ins → Scripts and Add-Ins** (`Shift+S`), open the **Add-Ins** tab, click **+**, and select the `PrintPrepTools` folder.
3. Select **PrintPrepTools** in the Add-Ins list and click **Run** (check **Run on Startup** to keep it loaded).

### Upgrading from Cricket Tools

Stop and remove the old **CricketTools** add-in first (delete its link in Fusion's `AddIns` folder), then install **PrintPrepTools** as above. On first run, existing export settings and isolation snapshots are copied automatically from the legacy `CricketTools` data folder, and designs isolated by Cricket Tools v1.0 still restore cleanly (removing the old in-design attribute once restored).

## Configuration

`PrintPrepTools/config.json` stores all project-specific settings and is **never overwritten** by the add-in. Edit this file to adapt the tools to a new robot or mechanical project:

| Key | Type / Default | Purpose |
| --- | --- | --- |
| `features` | object (all `true`) | Enable or disable individual commands (`isolate_prints`, `placeholders`, `paint_white`, `export_3mf`, `mirror_check`). |
| `printed_materials` | list of strings | Physical material names recognized as 3D-printed parts (takes precedence over placeholder name patterns). |
| `appearance` | string | Target appearance name for **Paint Prints White** (e.g. `"Printed - Flat White"`). |
| `appearance_fallback` | string | Fallback appearance copied and renamed to `appearance` if the primary appearance is not yet in open documents or libraries. |
| `isolate_include_hidden` | bool (`false`) | When `false`, printed bodies that are already hidden stay hidden during **Isolate Prints**. Set `true` to force hidden printed bodies visible when isolating. |
| `isolate_linked_bodies` | bool (`false`) | When `false`, **Isolate Prints** and **Show Placeholders** hide whole occurrences instead of editing body/folder light bulbs inside linked documents (keeping linked sources clean). Set `true` to also hide non-printed bodies inside mixed linked components (marks those source docs modified). |
| `placeholder.materials` | list of strings | Material names treated as placeholders (e.g. `"Massless Optical Reference"`, `"Air"`). |
| `placeholder.max_density` | number (`0.0`) or `null` | Maximum density in **`g/cm³`** treated as a placeholder (Fusion's internal `structural_Density` units such as `kg/mm³` or `kg/m³` are normalized automatically to `g/cm³`). Set `null` to disable density-based matching. |
| `placeholder.name_patterns` | list of regexes | Case-insensitive regex patterns matched against body names (e.g. `"FOV"`, `"placeholder"`, `"^Exclusion_"`, `"keepout"`). |
| `mirror.original` / `mirror.mirror` | strings | Occurrence names of the two sub-assemblies to compare in **Mirror Check**. |
| `mirror.strip` | list of strings | Suffixes/tokens stripped from component names when pairing original and mirrored components (e.g. `["(Mirror)"]`). |
| `mirror.mass_tolerance_g` | number (`0.01`) | Mass difference threshold in grams before flagging a component. |
| `mirror.placement_tolerance_mm` | number (`0.5`) | Position, AABB extents, and CoM error threshold in millimetres. |
| `mirror.plane_normal` | `[nx, ny, nz]` (`[1, 0, 0]`) | Normal vector of the mirror symmetry plane in root coordinates (defaults to root YZ plane, `X = 0`). |
| `mirror.plane_point` | `[x, y, z]` (`[0, 0, 0]`) | A point on the mirror symmetry plane in **millimetres** (allows off-origin symmetry planes). |
| `export` | object | Default values (`last_folder`, `mesh_refinement`, `send_to_print_utility`, `print_utility`) used until the first export saves your last-used choices in `state.json`. |
| `dev` | bool (`false`) | Adds a dev-only **Self Test** command that verifies undo grouping and modified-flag behaviour on scratch designs. |

### Runtime Files (Outside the Design)

| Path (macOS) | Path (Windows) | Purpose |
| --- | --- | --- |
| `~/Library/Application Support/PrintPrepTools/state.json` | `%APPDATA%\PrintPrepTools\state.json` | Last-used Export 3MF dialog choices |
| `~/Library/Application Support/PrintPrepTools/state/<prefix>_<sha256[:12]>.json` | `%APPDATA%\PrintPrepTools\state\<prefix>_<sha256[:12]>.json` | Isolation rollback snapshot for a saved document (unsaved `Untitled` docs stay in memory only, keyed per tab `creationId`) |
| `~/Library/Logs/PrintPrepTools/print_prep_tools.log` | `%LOCALAPPDATA%\PrintPrepTools\logs\print_prep_tools.log` | Rotating debug & timing log (1 MB, 3 backups) |

## Limits & Troubleshooting

- **Linked component still shows non-printed bodies after Isolate:** By default (`isolate_linked_bodies: false`), Isolate will not hide individual bodies inside a linked component that contains *both* printed and non-printed bodies, because doing so dirties the linked source document. Those paths are listed in the Text Commands palette.
- **Printed body stays dark after Paint Prints White:** Check the report for **occurrence appearance overrides** — an appearance applied to a parent occurrence in the assembly masks the underlying component body appearance.
- **Paint Prints White skipped a linked source document:** Linked sources are intentionally skipped if Fusion is offline, if the source already has unsaved edits, if a `~recovered` copy is open, or if the source's timeline marker is not at the end.
- **Mirror Check reports `NOT MIRRORED (orientation/extents)` or `(orientation/CoM)`:** Even when part centroids mirror cleanly, a 90° rotation changes reflected AABB extents and a 180° flip of an asymmetric part shifts its reflected center of mass. Placeholders and non-solid surfaces are excluded automatically from mass and AABB checks.
- **Broken external references:** Unreadable occurrences are skipped rather than crashing the command, and the skipped paths are summarized in the palette output.
- **Slicer hand-off didn't open all files at once:** Single-launch hand-off works automatically on macOS (`open -a <App>`) and on Windows when `print_utility` is a direct executable path. Otherwise Fusion sends each exported body file individually.
- **Where to find full reports and timings:** Open Fusion's **Text Commands** palette (`Cmd+Option+C` / `Ctrl+Alt+C`, set to **Txt**) or check `print_prep_tools.log`.

## Development

Toolbar icons and tool clips in `PrintPrepTools/resources` are generated from `tools/make_icons.py`:

```bash
python3 -m pip install pillow
python3 tools/make_icons.py
```

### Adding a Feature

Create `feature_<name>.py` exporting `COMMAND = pp_ui.Command(...)` and `created(args)` (toggles also implement `sync()`; features using custom events add `start()` / `stop()`), register it in `FEATURES` inside `PrintPrepTools.py`, add its toggle under `features` in `config.json`, and add its icon spec to `tools/make_icons.py`.

## Tests

The test suite runs completely offline against a simulated `adsk` API:

```bash
python3 -W default -m unittest discover -s tests -v
```

## Layout

| Path | What |
| --- | --- |
| `PrintPrepTools/` | The Fusion add-in folder (link this into Fusion's `AddIns` directory). |
| `PrintPrepTools/PrintPrepTools.py` | Entry point: loads config/state and builds the toolbar panel. |
| `PrintPrepTools/feature_isolate.py` | Isolate Prints (with schema-2 `entityToken` snapshots + schema-1/legacy restore). |
| `PrintPrepTools/feature_placeholders.py` | Show Placeholders. |
| `PrintPrepTools/feature_paint_white.py` | Paint Prints White (local + confirmed linked source batch). |
| `PrintPrepTools/feature_export_3mf.py` | Export Prints (3MF) + slicer hand-off. |
| `PrintPrepTools/feature_mirror_check.py` | Mirror Check (single-pass tree walk, live body-union AABB, CoM/spatial-hash matcher). |
| `PrintPrepTools/pp_core.py` | Settings, tab/document identity, density unit normalization, top-down cached `Scan`. |
| `PrintPrepTools/pp_visibility.py` | Ordered light bulb writes and component ownership checks. |
| `PrintPrepTools/pp_ui.py` | Event handlers, busy guard, throttled progress dialogs, toggle icons. |
| `PrintPrepTools/pp_log.py` | Rotating file logger, palette output, phase timers. |
| `PrintPrepTools/pp_selftest.py` | Dev-only scratch-design self test. |
| `PrintPrepTools/config.json` | Project settings. |
| `PrintPrepTools/resources/` | Generated light/dark/HiDPI icons and tool clips. |
| `tests/` | Offline unit tests and `fake_adsk.py` simulator. |
| `tools/make_icons.py` | Icon generator. |

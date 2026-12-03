# Fusion CAD Agent

Cursor skills, Python modeling SDK, automated auditor, and fail-closed AST guard hook for
designing and reviewing parametric mechanical parts and assemblies in Autodesk Fusion via MCP.

## Layout

| Path | What it is |
| --- | --- |
| `skills/fusion-senior-cad/` | Modeling workflow (`SKILL.md`), DFM tables (`standards.md`), API notes (`reference.md`), and executable scripts under `scripts/`. |
| `skills/fusion-senior-cad/scripts/cad_sdk.py` | Guarded Fusion modeling verbs (extrude, revolve, loft, sweep, holes, fillets/chamfers, patterns, joints, clearances, multi-view captures, parametric stress tests). |
| `skills/fusion-senior-cad/scripts/audit_design.py` | Read-only design auditor: timeline health, 3-bucket B-Rep interference check, sketch constraint checks, parameter hygiene, materials/mass, and assembly grounding. |
| `skills/fusion-senior-cad/scripts/shape2d.py` | Pure-Python 2D profile composer (booleans, bitangents, interior point sampler, SVG preview) for complex sketches. |
| `skills/fusion-senior-cad/scripts/cad_idioms.py` | Reusable higher-level Fusion modeling idioms built on `cad_sdk.py`. |
| `skills/fusion-cad-review/` | Independent, read-only Principal-Engineer sign-off audit skill (`SKILL.md`). |
| `hooks/fusion-cad-guard.py` | Fail-closed Cursor `preToolUse` AST hook that blocks raw/unsafe Fusion API calls (`filletFeatures.add`, `deleteFaceFeatures`, `isFixed = True`, unsanctioned saves, missing document assertions) before execution while allowing `readOnly: true` scripts. |
| `hooks.json` | Cursor hook registration for `fusion_mcp_execute`. |

## Setup

1. Clone this repository and `cd fusion-cad-agent`.
2. Symlink the skills and hook into `~/.cursor/` (so `git pull` updates them in place):

   ```bash
   mkdir -p ~/.cursor/skills ~/.cursor/hooks
   ln -s "$(pwd)/skills/fusion-senior-cad" ~/.cursor/skills/fusion-senior-cad
   ln -s "$(pwd)/skills/fusion-cad-review" ~/.cursor/skills/fusion-cad-review
   ln -s "$(pwd)/hooks/fusion-cad-guard.py" ~/.cursor/hooks/fusion-cad-guard.py
   ```

3. Merge `hooks.json` into `~/.cursor/hooks.json` (or copy it if you do not have one yet):

   ```bash
   cp hooks.json ~/.cursor/hooks.json
   ```

4. Ensure the Autodesk Fusion MCP server is enabled in Cursor and connected to Fusion.

## Tests

The pure-Python unit test suite covers the AST hook, `DesignBrief` validation, 3-bucket
interference classification, concise audit report compaction, and the 2D shape composer (no Fusion
instance required):

```bash
python3 -m unittest discover -s skills/fusion-senior-cad/tests -v
```

# `fusion-cad-cleanup` — 2-Mode Autodesk Fusion Cleanup & Re-Mastering

Cleans up messy or prototype Autodesk Fusion designs using the fastest safe path for the file:

## Mode 1 — Quick In-Place Tidy (`< 5 min`, `cad_cleanup.py`)
Operates on a **`Save As` copy** (`"<Name> Clean"`) while preserving 100% of native B-Rep geometry and timeline features (sheet metal, lofts, sweeps, T-splines, imported STEP solids):
- Grounds 1 root base and anchors floating occurrences with deduplicated rigid `AsBuiltJoint`s
- Unhides accidentally hidden fasteners/COTS (preserves `KEEP_OUT`/`REF_`) and deletes approved orphans idempotently across retries
- Semantically renames default features and sketches (`SK_<Comp>_01`, `EXT_<Comp>_01`, ...)
- Collapses contiguous ungrouped timeline items into named `TimelineGroup`s
- Opt-in role-scoped `fx` `UserParameter` promotion with automatic per-binding rollback on drift
- Fail-closed `< 1 s` delta verification (`verify_cleanup_delta`): compares uncapped defect totals, fails on any after-audit `check_errors` or `cleanup_receipt` failure, checks scalar geometry invariance (`ΔV`, `Δbbox`, `ΔCoM`), and stamps `clean_fingerprint` into `cleanup_report.json`

## Mode 2 — Full Clean-Sheet Parametric Re-Master (`20–60 min`, `cad_parity.py` + `cad_blueprint.py` + `cad_compiler.py`)
When a prismatic/mechanical prototype has deep structural timeline debt (root-level sketches, `SplitBody`/`Combine`/`DeleteFace`/`OffsetFaces`/`Position` hacks) and you want a true clean-sheet parametric master:
- 1-call forensic extraction (`spec_packet.json` + `baseline.smt` + ortho views) with mtime/size/document freshness guards
- Direct **1-part-per-call** `compile_part()` rebuild with per-part gate verification and fail-closed purge/packet checks
- Plane/`ProfileOffset`-hosted 100%-constrained sketches, real `fx` parameters, clean COTS + `AsBuiltJoint`s
- Phase 0 `suspected_local_fasteners` triage + spatial custom-to-linked upgrade path: dirty dummy screw cylinders can be upgraded directly to linked `Standard Components` fasteners (`insert_standard_fastener()` + `approved_cots_replacements`) and verified spatially within `5 mm` across parity Layers 1 & 2
- 7-layer parity verification with self-healing per-group `.parity_xor_cache.json` (keyed by volume, area, bbox, CoM, radius of gyration, and topology), exact B-Rep surface refinement on ASM Boolean XOR fallbacks, and 3x4 locked-camera visual diff triptychs

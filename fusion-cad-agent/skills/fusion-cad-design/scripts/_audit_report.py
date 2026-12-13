"""Concise audit report formatter and cleanup triage classifier (internal module for audit_design)."""

from __future__ import annotations

import sys


def _ad_mod():
    return sys.modules["audit_design"]


def build_concise_report(report: dict) -> dict:
    """Return a bounded, failure-prioritized concise summary of an audit report (omitting empty failure lists on PASS)."""
    cs = report.get("custom_scope", {})
    is_pass = report["verdict"] == "PASS"

    failures_all = list(report.get("failures", []))
    warnings_all = list(report.get("warnings", []))
    interferences_all = list(report.get("interferences", []))
    crashes_all = list(report.get("fastener_crash_interferences", []))
    keepouts_all = list(report.get("keepout_violations", []))
    clearances_all = list(report.get("clearance_checks", []))
    dfm_all = list(report.get("dfm_findings", []))

    clearances_prioritized = sorted(
        clearances_all,
        key=lambda c: (0 if isinstance(c, dict) and c.get("status") != "PASS" else 1),
    )
    dfm_prioritized = sorted(
        dfm_all,
        key=lambda d: (0 if isinstance(d, dict) and d.get("severity") == "FAIL" else 1),
    )

    cap_failures = 15
    cap_warnings = 15
    cap_interferences = 15
    cap_crashes = 15
    cap_clearances = 20
    cap_dfm = 15

    unhealthy_all = report.get("unhealthy_features", [])
    ungrouped_all = report.get("ungrouped_timeline_items", [])
    fixed_sk_all = cs.get("fixed_sketch_entities", [])
    unconstrained_all = cs.get("unconstrained_sketches", [])
    floating_all = report.get("floating_occurrences", [])
    unseated_all = report.get("unseated_hardware_occurrences", [])
    hidden_occs_all = report.get("hidden_occurrences", [])
    hidden_bodies_all = report.get("hidden_custom_bodies", [])
    slivers_all = report.get("sliver_or_surface_bodies", [])
    mats_all = report.get("custom_materials_mass", [])
    joints_all = report.get("kinematic_joints", [])
    intended_all = report.get("intended_fit_candidates", [])
    suspicious_all = report.get("suspicious_fit_candidates", [])
    out_of_date_all = report.get("out_of_date_references", [])

    truncated = (
        len(failures_all) > cap_failures
        or len(warnings_all) > cap_warnings
        or len(interferences_all) > cap_interferences
        or len(crashes_all) > cap_crashes
        or len(clearances_all) > cap_clearances
        or len(dfm_all) > cap_dfm
        or len(unhealthy_all) > 15
        or len(ungrouped_all) > 15
        or len(fixed_sk_all) > 15
        or len(unconstrained_all) > 10
        or len(floating_all) > 10
        or len(unseated_all) > 15
        or len(hidden_occs_all) > 10
        or len(hidden_bodies_all) > 10
        or len(slivers_all) > 10
        or len(mats_all) > 20
        or len(joints_all) > 15
        or len(intended_all) > 8
        or len(suspicious_all) > 12
        or len(out_of_date_all) > 15
    )

    out = {
        "response_format": "concise",
        "truncated": truncated,
        "verdict": report["verdict"],
        "document": report["document"],
        "creation_id": report["creation_id"],
        "saved_to_project": report["saved_to_project"],
        "design_type": report["design_type"],
        "units": report["units"],
        "design_brief_declared": report["design_brief_declared"],
        "counts": {
            "components": report["component_count"],
            "top_level_occurrences": len(report["top_level_occurrences"]),
            "rule1_root_bodies": report["rule1_root_bodies"],
            "timeline_items": report["timeline_count"],
            "timeline_leaves": report["timeline_leaf_count"],
            "timeline_groups": report["timeline_groups"],
            "unhealthy_features": len(unhealthy_all),
            "ungrouped_timeline_items": len(ungrouped_all),
            "duplicate_timeline_groups": len(report.get("duplicate_timeline_groups", [])),
            "non_parametric_base_features": len(report.get("non_parametric_base_features", [])),
            "user_parameters": len(report["user_parameters"]),
            "sketches_custom": cs.get("sketches_total", 0),
            "sketches_constrained": cs.get("fully_constrained", 0),
            "checked_interference_bodies": report["checked_interference_bodies"],
            "interference_batches": report.get("interference_batches", 0),
            "kinematic_joints": len(joints_all),
            "out_of_date_references": len(out_of_date_all),
        },
        "clean_fingerprint": report.get("clean_fingerprint"),
        "custom_materials_mass": mats_all[:20],
        "kinematic_joints": joints_all[:15],
        "intended_fit_candidates_count": len(intended_all),
        "verified_hardware_fits_count": report.get("verified_hardware_fits_count", 0),
        "coaxial_alignment": report.get("coaxial_alignment"),
        "sketch_placement": cs.get("sketch_placement", {}),
        "offset_planes_per_comp": cs.get("offset_planes_per_comp", {}),
        "timeline_hygiene_verdict": (report.get("timeline_hygiene") or {}).get("verdict", "PASS"),
    }

    for key, val, cap in (
        ("failures", failures_all, cap_failures),
        ("warnings", warnings_all, cap_warnings),
        ("interferences", interferences_all, cap_interferences),
        ("fastener_crash_interferences", crashes_all, cap_crashes),
        ("keepout_violations", keepouts_all, 15),
        ("unhealthy_features", unhealthy_all, 15),
        ("ungrouped_timeline_items", ungrouped_all, 15),
        ("clearance_checks", clearances_prioritized, cap_clearances),
        ("dfm_findings", dfm_prioritized, cap_dfm),
    ):
        if val or not is_pass:
            out[key] = val[:cap]
            out[f"{key}_total_count"] = len(val)

    for key, val, cap in (
        ("fail_reasons", report.get("fail_reasons", []), None),
        ("new_design_fail_reasons", report.get("new_design_fail_reasons", []), None),
        ("banned_features", report["banned_features"], None),
        ("snapshots", report["snapshots"], None),
        ("fixed_sketch_entities", fixed_sk_all, 15),
        ("unconstrained_sketches_sample", unconstrained_all, 10),
        ("floating_occurrences_sample", floating_all, 10),
        ("unseated_hardware_occurrences", unseated_all, 15),
        ("hidden_occurrences", hidden_occs_all, 10),
        ("hidden_custom_bodies", hidden_bodies_all, 10),
        ("sliver_or_surface_bodies", slivers_all, 10),
        ("intended_fit_candidates_sample", intended_all, 8),
        ("suspicious_fit_candidates", suspicious_all, 12),
        ("out_of_date_references", out_of_date_all, 15),
        ("brief_material_mismatches", report.get("brief_material_mismatches", []), None),
        ("check_errors", report.get("check_errors", []), None),
    ):
        if val or not is_pass:
            out[key] = val if cap is None else val[:cap]

    baseline_findings = report.get("baseline_cots_findings", [])
    if baseline_findings:
        out["baseline_cots_findings"] = baseline_findings[:15]
    fs = report.get("fastener_stackup")
    if isinstance(fs, dict) and (fs.get("issues") or fs.get("verdict") == "FAIL"):
        fs_issues = list(fs.get("issues") or [])
        out["fastener_stackup"] = {
            "checked": int(fs.get("checked", 0) or 0),
            "verdict": fs.get("verdict", "PASS"),
            "issues": fs_issues[:15],
            "issues_total_count": len(fs_issues),
        }

    waived_cots = report.get("waived_cots_collisions", [])
    if waived_cots:
        out["waived_cots_collisions"] = waived_cots[:15]
    waived_ko = report.get("waived_keepout_violations", [])
    if waived_ko:
        out["waived_keepout_violations"] = waived_ko[:15]
    waived_1to1 = report.get("waived_strict_1to1_interferences", [])
    if waived_1to1:
        out["waived_strict_1to1_interferences"] = waived_1to1[:15]
    dfm_adv = report.get("dfm_advisories", [])
    if dfm_adv:
        out["dfm_advisories"] = dfm_adv[:15]
    for opt_key in (
        "brief_unmatched_custom_parts",
        "brief_stale_part_keys",
        "unused_master_datums",
        "semantic_param_mismatches",
        "suspicious_param_shims",
        "zero_fx_components",
    ):
        opt_val = report.get(opt_key)
        if opt_val:
            out[opt_key] = opt_val[:15]

    return out


def classify_cleanup_triage(report: dict) -> dict:
    """Classify a design report into `CLEAN`, `SURGICAL_REWRITE`, or `CLEAN_SHEET_REMASTER`."""
    hard_triggers = []
    surgical_targets = []

    if report.get("design_type") != "Parametric":
        hard_triggers.append("direct_modeling_no_timeline")

    imported_groups = report.get("imported_history_groups") or {}
    imported_leaves = sum(imported_groups.values()) if isinstance(imported_groups, dict) else 0
    if imported_leaves >= 25 or len(imported_groups) >= 3:
        hard_triggers.append(f"unlinked_cots_history_bloat({len(imported_groups)} groups, {imported_leaves} leaves)")
    elif imported_groups:
        surgical_targets.append(f"replace_{len(imported_groups)}_local_cots_import_with_linked")

    snaps = report.get("snapshots") or []
    moves = report.get("move_or_copy_features") or []
    if snaps:
        hard_triggers.append(f"position_snapshots({len(snaps)})")
    if len(moves) >= 2:
        hard_triggers.append(f"multiple_move_or_copy_features({len(moves)})")
    elif moves:
        surgical_targets.append(f"replace_{len(moves)}_move_or_copy_feature")

    dup_grps = report.get("duplicate_timeline_groups") or []
    if dup_grps:
        hard_triggers.append(f"duplicate_or_overlapping_timeline_groups({len(dup_grps)})")

    base_feats = report.get("non_parametric_base_features") or []
    if base_feats:
        hard_triggers.append(f"non_parametric_base_features({len(base_feats)})")

    rule1 = int(report.get("rule1_root_bodies", 0) or 0)
    top_occs = report.get("top_level_occurrences") or []
    if rule1 > 0 and len(top_occs) >= 1:
        hard_triggers.append(f"rule1_stray_root_bodies({rule1})")

    banned = report.get("banned_features") or []
    if len(banned) >= 3:
        hard_triggers.append(f"widespread_banned_direct_edits({len(banned)})")
    elif banned:
        surgical_targets.append(f"remove_{len(banned)}_banned_direct_edits")

    cs = report.get("custom_scope") or {}
    hyg = report.get("timeline_hygiene") or {}
    if hyg.get("verdict") == "FAIL":
        hyg_issues = (
            len(hyg.get("coplanar_duplicate_cuts") or [])
            + len(hyg.get("extruded_fastener_holes") or [])
            + len(hyg.get("hand_modeled_fasteners") or [])
            + len(hyg.get("duplicate_construction_planes") or [])
            + len(hyg.get("high_plane_ratio_components") or [])
            + len(hyg.get("mirror_duplicate_features") or [])
            + len(hyg.get("aux_cutter_combines") or [])
            + len(hyg.get("expanded_groups") or [])
        )
        if hyg_issues >= 5:
            hard_triggers.append(f"timeline_hygiene_bloat({hyg_issues} violations)")
        elif hyg_issues > 0:
            surgical_targets.append(f"fix_{hyg_issues}_timeline_hygiene_violations")
    unhealthy = report.get("unhealthy_features") or []
    unconstrained = cs.get("unconstrained_sketches") or []
    fixed_sk = cs.get("fixed_sketch_entities") or []
    sk_total = int(cs.get("sketches_total", 0) or 0)
    floating = report.get("floating_occurrences") or []
    interferences = report.get("interferences") or []
    crashes = report.get("fastener_crash_interferences") or []
    ungrouped = report.get("ungrouped_timeline_items") or []
    hidden_occs = report.get("hidden_occurrences") or []
    hidden_bodies = report.get("hidden_custom_bodies") or []
    slivers = report.get("sliver_or_surface_bodies") or []
    user_params = report.get("user_parameters") or []
    default_named = cs.get("default_named") or []

    # High unconstrained sketch fraction or widespread timeline red/yellow
    if len(unhealthy) >= 5:
        hard_triggers.append(f"widespread_unhealthy_features({len(unhealthy)})")
    elif unhealthy:
        surgical_targets.append(f"repair_{len(unhealthy)}_unhealthy_features")

    if sk_total >= 4 and (len(unconstrained) / max(1, sk_total)) >= 0.50:
        hard_triggers.append(f"majority_unconstrained_sketches({len(unconstrained)}/{sk_total})")
    elif unconstrained:
        surgical_targets.append(f"constrain_{len(unconstrained)}_sketches")

    if fixed_sk:
        if len(fixed_sk) >= 3:
            hard_triggers.append(f"widespread_isFixed_cheats({len(fixed_sk)})")
        else:
            surgical_targets.append(f"replace_{len(fixed_sk)}_isFixed_sketches")

    if sk_total >= 4 and len(user_params) == 0:
        hard_triggers.append("zero_fx_parameters_on_complex_model")

    if floating:
        surgical_targets.append(f"anchor_{len(floating)}_floating_occurrences")
    if interferences or crashes:
        surgical_targets.append(f"resolve_{len(interferences)}_interferences_{len(crashes)}_crashes")
    fs_issues = [
        i for i in ((report.get("fastener_stackup") or {}).get("issues") or [])
        if i.get("severity") == "fail"
    ]
    if fs_issues:
        surgical_targets.append(f"fix_{len(fs_issues)}_fastener_stackup_violations")
    if ungrouped and int(report.get("timeline_leaf_count", 0) or 0) >= 6:
        surgical_targets.append(f"group_{len(ungrouped)}_ungrouped_timeline_items")
    if hidden_occs or hidden_bodies:
        surgical_targets.append(f"triage_{len(hidden_occs)}_hidden_occs_{len(hidden_bodies)}_hidden_bodies")
    if slivers:
        surgical_targets.append(f"clean_{len(slivers)}_slivers_or_surfaces")
    if len(default_named) >= 10:
        surgical_targets.append(f"rename_{len(default_named)}_default_features")

    failures = report.get("failures") or []
    if hard_triggers:
        verdict = "CLEAN_SHEET_REMASTER"
    elif failures or surgical_targets:
        verdict = "SURGICAL_REWRITE"
    else:
        verdict = "CLEAN"

    return {
        "verdict": verdict,
        "hard_triggers": hard_triggers,
        "surgical_targets": surgical_targets,
        "metrics": {
            "timeline_leaves": int(report.get("timeline_leaf_count", 0) or 0),
            "imported_cots_leaves": imported_leaves,
            "user_parameters": len(user_params),
            "sketches_total": sk_total,
            "unconstrained_sketches": len(unconstrained),
            "unhealthy_custom": len(unhealthy),
            "snapshots": len(snaps),
            "move_or_copy": len(moves),
            "banned_features": len(banned),
            "base_features": len(base_feats),
            "interferences": len(interferences),
            "fastener_crashes": len(crashes),
            "hidden_items": len(hidden_occs) + len(hidden_bodies),
        },
    }


def forensic_triage(design, report=None) -> dict:
    """Run (or reuse) full audit and return deterministic CLEAN / SURGICAL_REWRITE / CLEAN_SHEET_REMASTER triage."""
    _ad_mod()._heal_stdio()
    rep = report if report is not None else _ad_mod().audit(design, detailed=True)
    return rep.get("cleanup_triage") or classify_cleanup_triage(rep)


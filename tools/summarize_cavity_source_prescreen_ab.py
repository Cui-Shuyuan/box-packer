#!/usr/bin/env python3
"""Summarize a concurrent cavity source-solid pre-screen A/B run."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from typing import Any


def load(path: Path) -> Any:
    with path.open('r', encoding='utf-8-sig') as handle:
        return json.load(handle)


def number(doc: dict[str, Any], *path: str, default: Any = 0) -> Any:
    value: Any = doc
    for key in path:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def ratio(numerator: Any, denominator: Any) -> float | None:
    if not isinstance(numerator, (int, float)) or not isinstance(denominator, (int, float)):
        return None
    if denominator == 0:
        return None
    return numerator / denominator


def extract(run_dir: Path) -> dict[str, Any]:
    result = load(run_dir / 'result.json')
    cm = result.get('cavity_metrics', {})
    outcomes = cm.get('exact_outcomes', {})
    support = cm.get('support_lines', {})
    prescreen = cm.get('source_prescreen', {})
    phases = cm.get('phase_timing_ms', {})
    debug = result.get('debug_profile', {})
    worker_seconds = debug.get('worker_seconds_total', 0.0)
    unique = result.get('unique_states', 0)
    equations = result.get('face_equation_checks', 0)
    calls = outcomes.get('exact_check_calls', 0)
    partition = sum(outcomes.get(key, 0) for key in
                    ('exact_check_excluded', 'exact_check_possible',
                     'exact_check_unresolved'))
    return {
        'status': result.get('status'),
        'max_placed': result.get('max_placed'),
        'solutions': len(result.get('solutions', [])),
        'expanded_states': result.get('expanded_states'),
        'unique_states': unique,
        'face_equation_checks': equations,
        'exact_check_calls': calls,
        'exact_check_excluded': outcomes.get('exact_check_excluded'),
        'exact_check_possible': outcomes.get('exact_check_possible'),
        'exact_check_unresolved': outcomes.get('exact_check_unresolved'),
        'exact_check_timeouts': outcomes.get('exact_check_timeouts'),
        'exact_check_worker_seconds': outcomes.get('exact_check_worker_seconds'),
        'source_prescreen_enabled': prescreen.get('enabled'),
        'source_prescreen_checks': prescreen.get('checks'),
        'source_prescreen_used': prescreen.get('used'),
        'source_prescreen_fallback': prescreen.get('fallback'),
        'source_center_domain_available': prescreen.get('center_domain_available'),
        'source_center_domain_incomplete_cell_limit':
            prescreen.get('center_domain_incomplete_cell_limit'),
        'source_center_domain_incomplete_budget':
            prescreen.get('center_domain_incomplete_budget'),
        'source_center_cells_total': prescreen.get('center_cells_total'),
        'source_center_cells_min': prescreen.get('center_cells_min'),
        'source_center_cells_mean': prescreen.get('center_cells_mean'),
        'source_center_cells_max': prescreen.get('center_cells_max'),
        'source_solids_before': prescreen.get('solids_before'),
        'source_solids_after': prescreen.get('solids_after'),
        'source_solids_skipped': prescreen.get('solids_skipped'),
        'source_prescreen_ms': prescreen.get('source_prescreen_ms'),
        'support_line_generation_ms': prescreen.get(
            'support_line_generation_ms', phases.get('support_line_generation_ms')),
        'source_prescreen_skipped_ratio': prescreen.get('skipped_ratio'),
        'source_prescreen_prescreen_before_free_space': prescreen.get(
            'prescreen_before_free_space'),
        'source_prescreen_fallback_disabled':
            number(prescreen, 'fallback_reasons', 'disabled'),
        'source_prescreen_fallback_no_center_domain':
            number(prescreen, 'fallback_reasons', 'no_center_domain'),
        'source_prescreen_fallback_budget_expired':
            number(prescreen, 'fallback_reasons', 'budget_expired'),
        'source_prescreen_fallback_radius_invalid':
            number(prescreen, 'fallback_reasons', 'radius_invalid'),
        'source_prescreen_fallback_no_reduction':
            number(prescreen, 'fallback_reasons', 'no_reduction'),
        'source_prescreen_fallback_all_solids_skipped':
            number(prescreen, 'fallback_reasons', 'all_solids_skipped'),
        'source_prescreen_fallback_exception_or_failure':
            number(prescreen, 'fallback_reasons', 'exception_or_failure'),
        'support_lines_before': support.get('support_lines_before_localization'),
        'support_lines_after': support.get('support_lines_after_localization'),
        'support_localization_checks': support.get('support_localization_checks'),
        'support_localization_used': support.get('support_localization_used'),
        'support_localization_fallback': support.get('support_localization_fallback'),
        'exact_zero_angle_ms': phases.get('exact_zero_angle_ms'),
        'exact_free_space_ms': phases.get('exact_free_space_ms'),
        'core_exclusion_ms': phases.get('core_exclusion_ms'),
        'z_projection_setup_ms': phases.get('z_projection_setup_ms'),
        'critical_events_ms': phases.get('critical_events_ms'),
        'at_angle_verification_ms': phases.get('at_angle_verification_ms'),
        'worker_seconds_total': worker_seconds,
        'unique_states_per_worker_second': ratio(unique, worker_seconds),
        'face_equation_checks_per_worker_second': ratio(equations, worker_seconds),
        'counter_partition_consistent': calls == partition,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_root', type=Path)
    args = parser.parse_args()
    root = args.run_root.resolve()
    launch = load(root / 'launch.json')
    completion = load(root / 'completion.json')
    control = extract(root / 'control')
    treatment = extract(root / 'treatment')

    comparison: dict[str, Any] = {}
    for key, control_value in control.items():
        treatment_value = treatment.get(key)
        entry: dict[str, Any] = {
            'control': control_value,
            'treatment': treatment_value,
        }
        if isinstance(control_value, (int, float)) and isinstance(treatment_value, (int, float)):
            entry['delta'] = treatment_value - control_value
            entry['ratio_treatment_over_control'] = ratio(treatment_value, control_value)
        comparison[key] = entry

    both_zero = completion.get('control_exit_code') == 0 and \
                completion.get('treatment_exit_code') == 0
    both_results = bool(completion.get('control_result_exists')) and \
                   bool(completion.get('treatment_result_exists'))
    source_used = (treatment.get('source_prescreen_used') or 0) > 0
    source_reduced = (treatment.get('source_solids_after') or 0) < \
                     (treatment.get('source_solids_before') or 0)
    summary = {
        'schema': 'cavity-source-prescreen-ab-summary/v1',
        'run_root': str(root),
        'launch': launch,
        'completion': completion,
        'comparison': comparison,
        'verification': {
            'both_processes_exit_zero': both_zero,
            'both_results_exist': both_results,
            'control_exact_counter_partition_consistent':
                control['counter_partition_consistent'],
            'treatment_exact_counter_partition_consistent':
                treatment['counter_partition_consistent'],
            'source_prescreen_used_in_treatment': source_used,
            'source_solids_reduced_in_treatment': source_reduced,
            'line_localization_switch_absent_from_both':
                all('--cavity-line-localization' not in
                    launch.get(side, {}).get('arguments', [])
                    for side in ('control', 'treatment')),
            'no_false_excluded_proof_claimed_by_metrics_accounting':
                control['counter_partition_consistent'] and
                treatment['counter_partition_consistent'],
            'note': (
                'Per-state false-excluded equivalence is covered by the source-prescreen '
                'regression and the unchanged full-solid exact path. Concurrent A/B timing '
                'is scheduling-sensitive; only the switch-level counts and process '
                'completion are treated as direct evidence.'
            ),
        },
    }
    text = json.dumps(summary, indent=2, ensure_ascii=False)
    (root / 'summary.json').write_text(text + '\n', encoding='utf-8')
    print(text)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

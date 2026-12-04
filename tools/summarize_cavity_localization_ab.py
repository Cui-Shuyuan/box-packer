#!/usr/bin/env python3
"""Summarize a concurrent cavity-line-localization A/B run."""
from __future__ import annotations
import argparse, json
from pathlib import Path
from typing import Any

def load(path: Path) -> Any:
    with path.open('r', encoding='utf-8-sig') as f:
        return json.load(f)

def metric(doc: dict[str, Any], path: list[str], default: Any = None) -> Any:
    cur: Any = doc
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            return default
        cur = cur[key]
    return cur

def extract(root: Path) -> dict[str, Any]:
    result = load(root / 'result.json')
    cm = result.get('cavity_metrics', {})
    outcomes = cm.get('exact_outcomes', {})
    support = cm.get('support_lines', {})
    phases = cm.get('phase_timing_ms', {})
    subtree = cm.get('subtree_proxy', {})
    debug = result.get('debug_profile', {})
    worker_seconds = debug.get('worker_seconds_total', 0.0)
    unique = result.get('unique_states', 0)
    equations = result.get('face_equation_checks', 0)
    return {
        'status': result.get('status'),
        'max_placed': result.get('max_placed'),
        'solutions': len(result.get('solutions', [])),
        'expanded_states': result.get('expanded_states'),
        'unique_states': unique,
        'face_equation_checks': equations,
        'exact_check_calls': outcomes.get('exact_check_calls'),
        'exact_check_excluded': outcomes.get('exact_check_excluded'),
        'exact_check_unresolved': outcomes.get('exact_check_unresolved'),
        'exact_check_timeouts': outcomes.get('exact_check_timeouts'),
        'exact_check_worker_seconds': outcomes.get('exact_check_worker_seconds'),
        'cavity_pruned_states': subtree.get('cavity_pruned_states'),
        'support_lines_before': support.get('support_lines_before_localization'),
        'support_lines_after': support.get('support_lines_after_localization'),
        'support_localization_used': support.get('support_localization_used'),
        'support_localization_fallback': support.get('support_localization_fallback'),
        'critical_events_ms': phases.get('critical_events_ms'),
        'at_angle_verification_ms': phases.get('at_angle_verification_ms'),
        'worker_seconds_total': worker_seconds,
        'unique_states_per_worker_second': unique / worker_seconds if worker_seconds else None,
        'face_equation_checks_per_worker_second': equations / worker_seconds if worker_seconds else None,
        'counter_partition_consistent': (
            outcomes.get('exact_check_calls') ==
            sum(outcomes.get(k, 0) for k in
                ('exact_check_excluded', 'exact_check_possible', 'exact_check_unresolved'))
        ),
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
    keys = list(control)
    comparison = {}
    for key in keys:
        a, b = control[key], treatment[key]
        comparison[key] = {'control': a, 'treatment': b}
        if isinstance(a, (int, float)) and isinstance(b, (int, float)):
            comparison[key]['delta'] = b - a
            comparison[key]['ratio_treatment_over_control'] = (b / a) if a else None
    summary = {
        'schema': 'cavity-localization-ab-summary/v1',
        'run_root': str(root),
        'launch': launch,
        'completion': completion,
        'comparison': comparison,
        'verification': {
            'both_processes_exit_zero': completion.get('control_exit_code') == 0 and
                                         completion.get('treatment_exit_code') == 0,
            'both_results_exist': completion.get('control_result_exists') and
                                  completion.get('treatment_result_exists'),
            'control_exact_counter_partition_consistent': control['counter_partition_consistent'],
            'treatment_exact_counter_partition_consistent': treatment['counter_partition_consistent'],
            'no_false_excluded_proof_claimed_by_metrics_accounting':
                control['counter_partition_consistent'] and treatment['counter_partition_consistent'],
            'note': 'Per-state false-excluded equivalence is covered by the production localization regression; '
                    'the A/B summary only verifies process completion and exact-outcome accounting.'
        }
    }
    text = json.dumps(summary, indent=2, ensure_ascii=False)
    (root / 'summary.json').write_text(text + '\n', encoding='utf-8')
    print(text)
    return 0

if __name__ == '__main__':
    raise SystemExit(main())

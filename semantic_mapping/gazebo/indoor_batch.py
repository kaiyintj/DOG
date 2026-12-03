"""Run a declared batch with owned processes and explicit, independent acceptance.

Each attempt has a fresh directory. The completed batch never imports code from
another result directory. This entry point runs simulation only when invoked;
historical batches and their frozen scoring remain unchanged.
"""

import argparse
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import sys

import yaml

from semantic_mapping.gazebo.experiment_run import run_attempt, should_retry


def _write_json(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def _contact_environment(output, plugin, allowed_models, robot):
    """Attach an explicitly chosen existing Gazebo system plugin to this batch."""
    if plugin is None:
        return {}
    executable = shutil.which('gzserver')
    if executable is None:
        raise ValueError('gzserver is unavailable in the simulation environment')
    # A local command adapter is needed because gazebo_ros invokes gzserver by
    # name. It only changes this batch's PATH, not the workspace installation.
    command_dir = output / 'contact_command'
    command_dir.mkdir()
    adapter = command_dir / 'gzserver'
    adapter.write_text('#!/bin/sh\nexec ' + shlex.quote(executable) + ' -s '
                       + shlex.quote(str(plugin)) + ' "$@"\n')
    adapter.chmod(0o755)
    return {'PATH': str(command_dir) + os.pathsep + os.environ.get('PATH', ''),
            'GO2_CONTACT_AUDIT_ALLOWED': ' '.join(allowed_models),
            'GO2_CONTACT_AUDIT_ROBOT': robot}


def _read_report(run_dir):
    path = run_dir / 'result.json'
    if not path.exists():
        return {'passed': False, 'reason': 'missing_run_result'}
    try:
        return json.loads(path.read_text())
    except (json.JSONDecodeError, UnicodeDecodeError) as exc:
        return {'passed': False, 'reason': 'invalid_run_result',
                'recording_unverified': True, 'result_error': str(exc)}


def run_batch(manifest, output, *, cases=None,
              nav_params=None, contract=None, contact_plugin=None,
              allowed_models=('ground',), robot='go2', timeout_wall_sec=900, gazebo_uris=None):
    """Run the selected fixed cases, accounting for every attempt and final case."""
    manifest, output = Path(manifest).resolve(), Path(output).resolve()
    declaration = yaml.safe_load(manifest.read_text())
    declared = [item['id'] for item in declaration['cases']]
    case_definitions = {item['id']: {**declaration, **item} for item in declaration['cases']}
    selected = list(cases) if cases is not None else declared
    if not selected or len(selected) != len(set(selected)) or not set(selected) <= set(declared):
        raise ValueError('Cases must be a nonempty, unique subset of the manifest')
    if len(declared) != len(set(declared)):
        raise ValueError('Manifest has duplicate case ids')
    contract_data = None if contract is None else json.loads(Path(contract).read_text())
    if not math.isfinite(timeout_wall_sec) or timeout_wall_sec <= 0:
        raise ValueError('A finite positive wall-time budget is required')
    if contract_data is not None:
        from semantic_mapping.gazebo.task_acceptance import AcceptanceContract
        accepted_class = AcceptanceContract.from_mapping(contract_data).target_class
        if any(case_definitions[case].get('expected') == 'navigation_success'
               and case_definitions[case].get('target_class') != accepted_class
               for case in selected):
            raise ValueError('Acceptance contract target_class does not match the selected cases')
    if nav_params is not None:
        nav_params = Path(nav_params).resolve()
        if not nav_params.is_file():
            raise ValueError('Nav2 parameters file does not exist')
    if contact_plugin is not None:
        contact_plugin = Path(contact_plugin).resolve(strict=True)
    output.mkdir(parents=True, exist_ok=False)
    config = output / 'config'
    config.mkdir()
    frozen_manifest = config / 'manifest.yaml'
    shutil.copyfile(manifest, frozen_manifest)
    if nav_params is not None:
        copied_nav = config / 'navigation_params.yaml'
        shutil.copyfile(nav_params, copied_nav)
        nav_params = copied_nav
    if contract_data is not None:
        _write_json(config / 'acceptance_contract.json', contract_data)
    environment = {**os.environ, **_contact_environment(
        output, contact_plugin, allowed_models, robot)}
    _write_json(config / 'batch.json', {
        'cases': selected,
        'timeout_wall_sec': timeout_wall_sec, 'contact_plugin': str(contact_plugin)
        if contact_plugin else None, 'allowed_contact_models': list(allowed_models),
        'contact_robot': robot, 'retry_rule': 'one startup retry; never after query or goal',
        'historical_results_modified': False,
    })
    finals, attempts = [], []
    with (output / 'attempts.jsonl').open('x') as log:
        for case in selected:
            for attempt in (1, 2):
                folder = output / 'trials' / case / f'attempt_{attempt}'
                folder.mkdir(parents=True)
                run_dir, audit = folder / 'run', folder / 'contact_audit_raw.log'
                command = [sys.executable, '-m', 'semantic_mapping.gazebo.indoor_benchmark',
                           '--manifest', str(frozen_manifest), '--case', case,
                           '--output', str(run_dir)]
                if nav_params is not None:
                    command.extend(['--nav-params-file', str(nav_params)])
                env = dict(environment)
                if gazebo_uris is not None:
                    env['GAZEBO_MASTER_URI'] = next(gazebo_uris)
                if contact_plugin is not None:
                    env['GO2_CONTACT_AUDIT_OUT'] = str(audit)
                execution = run_attempt(command, folder / 'execution.log', env=env,
                                        timeout_wall_sec=timeout_wall_sec)
                report = _read_report(run_dir)
                # Read the bridge log before considering a retry even when a
                # crashed benchmark could not finish its structured report.
                simulation_log = run_dir / 'simulation.log'
                goal_seen = simulation_log.exists() and '收到语义导航目标' in simulation_log.read_text(
                    errors='replace')
                query_seen = 'benchmark: query sent:' in (folder / 'execution.log').read_text(
                    errors='replace')
                remaining = sorted(set(execution['remaining_owned_pids'])
                                   | set(report.get('remaining_owned_pids') or []))
                retry_input = {**report, 'remaining_owned_pids': remaining}
                unknown_result = goal_seen or query_seen or report.get('recording_unverified')
                retry = not unknown_result and should_retry(retry_input, attempt=attempt)
                acceptance = None
                if contract_data is not None and not report.get('case'):
                    acceptance = {'success': False, 'functional_success': None,
                                  'safety': 'UNVERIFIED', 'stage': 'RESULT_UNVERIFIED'
                                  if unknown_result else 'STARTUP_FAILURE'}
                elif (contract_data is not None
                      and case_definitions[case].get('expected') != 'navigation_success'):
                    acceptance = {'success': None, 'functional_success': None,
                                  'safety': 'N/A', 'stage': 'NOT_APPLICABLE'}
                elif contract_data is not None:
                    from semantic_mapping.offline.score_navigation_task import evaluate_run
                    try:
                        acceptance = evaluate_run(run_dir, contract_data,
                                                  audit if audit.is_file() else None)
                    except Exception as exc:
                        acceptance = {'success': False, 'functional_success': False,
                                      'safety': 'UNVERIFIED', 'stage': 'EVALUATION_ERROR',
                                      'error': f'{type(exc).__name__}: {exc}'}
                record = {'case': case, 'attempt': attempt, 'execution': execution,
                          'reason': report.get('reason'), 'bridge_goal_seen': bool(goal_seen),
                          'query_seen_in_log': query_seen,
                          'remaining_owned_pids': remaining,
                          'result_error': report.get('result_error'),
                          'gazebo_master_uri': env.get('GAZEBO_MASTER_URI'),
                          'will_retry': bool(retry),
                          'functional_chain_passed': bool(report.get('passed')),
                          'acceptance': acceptance}
                _write_json(folder / 'attempt.json', record)
                attempts.append(record)
                log.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
                log.flush()
                if not retry:
                    break
            finals.append(record)
            # Preserve progress if the caller interrupts between cases.
            with (output / 'summary.json').open('w') as summary:
                json.dump({'planned_cases': selected, 'completed_cases': len(finals),
                           'attempt_count': len(attempts), 'per_case': finals,
                           'unstarted_cases': selected[len(finals):],
                           'functional_chain_passed': sum(
                               r['functional_chain_passed'] for r in finals),
                           'task_functional_success': (sum(
                               bool(r['acceptance'] and r['acceptance'].get('functional_success'))
                               for r in finals) if contract_data else None),
                           'strict_success': (sum(
                               bool(r['acceptance'] and r['acceptance'].get('success'))
                               for r in finals) if contract_data else None),
                           'stop_reason': ('owned_process_cleanup_incomplete'
                                           if remaining else None),
                           'acceptance_scope': 'explicit_contract' if contract_data else
                           'functional_chain_only'}, summary, ensure_ascii=False, indent=2)
                summary.write('\n')
            if remaining:
                break
    return finals


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case', action='append',
                        help='Repeat for a declared subset; default all')
    parser.add_argument('--nav-params-file', type=Path)
    parser.add_argument('--contract', type=Path, help='Explicit independent acceptance JSON')
    parser.add_argument('--contact-plugin', type=Path,
                        help='Existing compiled Gazebo audit plugin')
    parser.add_argument('--allowed-contact-model', action='append')
    parser.add_argument('--robot', default='go2')
    parser.add_argument('--timeout-wall-sec', type=float, default=900)
    args = parser.parse_args(argv)
    finals = run_batch(args.manifest, args.output, cases=args.case,
                       nav_params=args.nav_params_file, contract=args.contract,
                       contact_plugin=args.contact_plugin,
                       allowed_models=args.allowed_contact_model or ('ground',),
                       robot=args.robot, timeout_wall_sec=args.timeout_wall_sec)
    print(json.dumps({'completed_cases': len(finals),
                      'summary': str(args.output / 'summary.json')}))
    return 1 if any(r['remaining_owned_pids'] for r in finals) else 0


if __name__ == '__main__':
    raise SystemExit(main())

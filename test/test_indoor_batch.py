"""Exercise the maintained batch path without launching ROS or Gazebo."""

import json
from pathlib import Path

import pytest
import yaml

from semantic_mapping.gazebo.indoor_batch import run_batch
from semantic_mapping.gazebo import indoor_batch


def manifest(tmp_path):
    path = tmp_path / 'manifest.yaml'
    path.write_text(yaml.safe_dump({'expected': 'navigation_success', 'target_class': 'chair',
                                    'cases': [{'id': 'first'}, {'id': 'second'}]}))
    return path


def fake_attempt(monkeypatch, reports):
    calls = []

    def run(command, log_path, **kwargs):
        calls.append((command, kwargs))
        folder = Path(command[command.index('--output') + 1])
        folder.mkdir()
        report, bridge_goal = reports[len(calls) - 1]
        if report is not None:
            (folder / 'result.json').write_text(json.dumps(report))
        (folder / 'simulation.log').write_text('收到语义导航目标' if bridge_goal else '')
        query_sent = (report or {}).get('recording', {}).get('query', {}).get('sent')
        log_path.write_text('benchmark: query sent: chair\n' if query_sent else '')
        return {'returncode': 1, 'timed_out': False, 'remaining_owned_pids': [], 'wall_sec': .1}

    monkeypatch.setattr('semantic_mapping.gazebo.indoor_batch.run_attempt', run)
    return calls


def test_batch_retries_only_startup_and_records_every_attempt(tmp_path, monkeypatch):
    started = {'recording': {'query': {'sent': True}}, 'reason': 'no_target', 'passed': False}
    calls = fake_attempt(monkeypatch, [({'reason': 'startup_failed'}, False),
                                       (started, False), (started, False)])
    output = tmp_path / 'batch'
    finals = run_batch(manifest(tmp_path), output)
    assert len(calls) == 3
    assert [row['attempt'] for row in finals] == [2, 1]
    assert len((output / 'attempts.jsonl').read_text().splitlines()) == 3
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['planned_cases'] == ['first', 'second'] and summary['completed_cases'] == 2
    assert summary['acceptance_scope'] == 'functional_chain_only'
    with pytest.raises(FileExistsError):
        run_batch(tmp_path / 'manifest.yaml', output)


def test_batch_crash_after_goal_does_not_retry_and_retains_configuration(tmp_path, monkeypatch):
    calls = fake_attempt(monkeypatch, [(None, True)])
    nav = tmp_path / 'nav.yaml'
    nav.write_text('global_costmap: {}\n')
    result = run_batch(manifest(tmp_path), tmp_path / 'batch', cases=['first'],
                       nav_params=nav)
    assert len(calls) == 1 and not result[0]['will_retry']
    command, _ = calls[0]
    assert Path(command[command.index('--nav-params-file') + 1]).read_text() == nav.read_text()


@pytest.mark.parametrize(('query_seen', 'stage', 'attempt_count'), [
    (False, 'STARTUP_FAILURE', 2),
    (True, 'RESULT_UNVERIFIED', 1),
])
def test_missing_result_classification_and_retry_follow_query_log(
        tmp_path, monkeypatch, query_seen, stage, attempt_count):
    calls = fake_attempt(monkeypatch, [(None, False), (None, False)])
    original = indoor_batch.run_attempt

    def crash(command, log_path, **kwargs):
        execution = original(command, log_path, **kwargs)
        if query_seen:
            log_path.write_text('benchmark: query sent: chair\n')
        return execution

    monkeypatch.setattr('semantic_mapping.gazebo.indoor_batch.run_attempt', crash)
    contract = tmp_path / 'contract.json'
    contract.write_text('{"primary_success_radius_m":1.5}')
    output = tmp_path / 'batch'
    result = run_batch(manifest(tmp_path), output, cases=['first'], contract=contract)
    attempts = [json.loads(line) for line in (output / 'attempts.jsonl').read_text().splitlines()]
    assert len(calls) == len(attempts) == attempt_count
    assert result == [attempts[-1]]
    assert [row['will_retry'] for row in attempts] == [True] * (attempt_count - 1) + [False]
    for row in attempts:
        assert row['query_seen_in_log'] is query_seen
        assert not row['bridge_goal_seen']
        assert row['reason'] == 'missing_run_result'
        assert row['acceptance'] == {'success': False, 'functional_success': None,
                                     'safety': 'UNVERIFIED', 'stage': stage}


def test_batch_uses_independent_acceptance_without_old_directory_import(tmp_path, monkeypatch):
    fake_attempt(monkeypatch, [({'passed': True, 'case': {'target_class': 'chair'}}, False)])
    seen = []

    def evaluate(run_dir, contract, contact):
        seen.append((run_dir, contract, contact))
        return {'success': False, 'functional_success': True, 'safety': 'UNVERIFIED'}

    monkeypatch.setattr('semantic_mapping.offline.score_navigation_task.evaluate_run', evaluate)
    contract = tmp_path / 'contract.json'
    contract.write_text('{"primary_success_radius_m":1.5}')
    result = run_batch(manifest(tmp_path), tmp_path / 'batch', cases=['first'], contract=contract)
    assert len(seen) == 1
    assert result[0]['functional_chain_passed'] and not result[0]['acceptance']['success']
    assert result[0]['acceptance']['safety'] == 'UNVERIFIED'


def test_batch_stops_before_next_case_when_owned_cleanup_is_incomplete(tmp_path, monkeypatch):
    calls = fake_attempt(monkeypatch, [({'recording': {'query': {'sent': True}}}, False)])
    original = indoor_batch.run_attempt

    def incomplete(*args, **kwargs):
        result = original(*args, **kwargs)
        result['remaining_owned_pids'] = [12345]
        return result

    monkeypatch.setattr('semantic_mapping.gazebo.indoor_batch.run_attempt', incomplete)
    output = tmp_path / 'batch'
    run_batch(manifest(tmp_path), output)
    summary = json.loads((output / 'summary.json').read_text())
    assert len(calls) == 1 and summary['unstarted_cases'] == ['second']
    assert summary['stop_reason'] == 'owned_process_cleanup_incomplete'


def test_inner_benchmark_residual_processes_also_stop_the_batch(tmp_path, monkeypatch):
    calls = fake_attempt(monkeypatch, [({'reason': 'owned_process_cleanup_incomplete',
                                        'remaining_owned_pids': [12345]}, False)])
    output = tmp_path / 'batch'
    finals = run_batch(manifest(tmp_path), output)
    assert len(calls) == 1 and finals[0]['remaining_owned_pids'] == [12345]
    summary = json.loads((output / 'summary.json').read_text())
    assert summary['stop_reason'] == 'owned_process_cleanup_incomplete'
    assert summary['unstarted_cases'] == ['second']


def test_damaged_result_still_records_attempt_and_checks_bridge_goal(tmp_path, monkeypatch):
    calls = fake_attempt(monkeypatch, [(None, True)])
    original = indoor_batch.run_attempt

    def incomplete_json(command, *args, **kwargs):
        execution = original(command, *args, **kwargs)
        run_dir = Path(command[command.index('--output') + 1])
        (run_dir / 'result.json').write_text('{"recording":')
        return execution

    monkeypatch.setattr('semantic_mapping.gazebo.indoor_batch.run_attempt', incomplete_json)
    output = tmp_path / 'batch'
    result = run_batch(manifest(tmp_path), output, cases=['first'])
    assert len(calls) == 1 and result[0]['bridge_goal_seen'] and not result[0]['will_retry']
    assert result[0]['reason'] == 'invalid_run_result'
    assert len((output / 'attempts.jsonl').read_text().splitlines()) == 1
    assert json.loads((output / 'summary.json').read_text())['completed_cases'] == 1


def test_contract_cannot_silently_score_another_target_class(tmp_path, monkeypatch):
    calls = fake_attempt(monkeypatch, [])
    contract = tmp_path / 'table_contract.json'
    contract.write_text('{"target_class":"table"}')
    with pytest.raises(ValueError, match='target_class'):
        run_batch(manifest(tmp_path), tmp_path / 'batch', contract=contract)
    assert not calls and not (tmp_path / 'batch').exists()

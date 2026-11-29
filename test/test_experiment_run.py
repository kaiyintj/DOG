"""Exercise the same ownership/retry seam used by benchmark and batch callers."""

import os
import subprocess
import sys
import time

import psutil
import pytest

from semantic_mapping.gazebo.experiment_run import (
    OwnedExperiment, run_attempt, should_retry,
)


def _python(code, *args):
    return [sys.executable, '-c', code, *map(str, args)]


def _wait_for_file(path):
    limit = time.monotonic() + 5
    while not path.exists() and time.monotonic() < limit:
        time.sleep(.01)
    assert path.exists(), 'test process did not start'


def _running(pid):
    try:
        return psutil.Process(pid).status() != psutil.STATUS_ZOMBIE
    except psutil.NoSuchProcess:
        return False


def test_context_stops_only_its_commands_and_cleans_after_exception():
    unrelated = subprocess.Popen(_python('import time; time.sleep(60)'))
    try:
        with pytest.raises(RuntimeError, match='observation failed'):
            with OwnedExperiment() as experiment:
                first = experiment.start(_python('import time; time.sleep(60)'),
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                second = experiment.start(_python('import time; time.sleep(60)'),
                                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                assert os.getsid(first.pid) == first.pid
                assert os.getsid(second.pid) == second.pid
                raise RuntimeError('observation failed')
        assert first.poll() is not None and second.poll() is not None
        assert experiment.remaining_owned_pids == []
        assert unrelated.poll() is None
    finally:
        unrelated.terminate()
        unrelated.wait(timeout=3)


def test_cleanup_finds_child_after_launch_parent_exits(tmp_path):
    pid_file = tmp_path / 'orphan.pid'
    code = (
        'import subprocess,sys; from pathlib import Path; '
        'p=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); '
        'Path(sys.argv[1]).write_text(str(p.pid))')
    with OwnedExperiment() as experiment:
        parent = experiment.start(_python(code, pid_file),
                                  stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        _wait_for_file(pid_file)
        child_pid = int(pid_file.read_text())
        parent.wait(timeout=3)
        assert _running(child_pid)
    assert not _running(child_pid)
    assert experiment.remaining_owned_pids == []


def test_run_attempt_records_timeout_and_preserves_unrelated_process(tmp_path):
    unrelated = subprocess.Popen(_python('import time; time.sleep(60)'))
    try:
        result = run_attempt(
            _python('import time; print("started",flush=True); time.sleep(60)'),
            tmp_path / 'attempt.log', timeout_wall_sec=.2)
        assert result['timed_out'] is True and result['returncode'] is not None
        assert result['remaining_owned_pids'] == []
        assert 'started' in (tmp_path / 'attempt.log').read_text()
        assert unrelated.poll() is None
    finally:
        unrelated.terminate()
        unrelated.wait(timeout=3)


def test_run_attempt_keeps_success_log_and_never_overwrites_it(tmp_path):
    log = tmp_path / 'attempt.log'
    result = run_attempt(_python('print("completed")'), log, timeout_wall_sec=3)
    assert result['returncode'] == 0 and result['timed_out'] is False
    assert log.read_text().strip() == 'completed'
    with pytest.raises(FileExistsError):
        run_attempt(_python('print("overwritten")'), log, timeout_wall_sec=3)
    assert log.read_text().strip() == 'completed'


@pytest.mark.parametrize('result', [
    {'ready': True},
    {'recording': {'readiness': {'passed': True}}},
    {'recording': {'query': {'sent': True}}},
    {'recording': {'target_poses': [{'position': [1, 2, 3]}]}},
    {'recording': {'goal_poses': [{'position': [1, 2, 3]}]}},
    {'recording': {'bridge_events': [{'event': 'ABORTED'}]}},
    {'goals_published': 1},
    {'target_published': True},
    {'goal_seen_in_bridge_log': True},
    {'passed': True},
    {'remaining_owned_pids': [123]},
])
def test_retry_is_forbidden_after_observation_or_goal(result):
    assert not should_retry(result)


def test_retry_allows_only_one_startup_recovery():
    failure = {'reason': 'startup_failure', 'recording': {'readiness': {'passed': False}}}
    assert should_retry(failure, attempt=1)
    assert not should_retry(failure, attempt=2)
    assert not should_retry(failure, attempt=1, bridge_goal_seen=True)

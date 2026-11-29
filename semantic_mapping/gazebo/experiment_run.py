"""Own the processes and retry budget of one local experiment attempt.

Each started command has its own session. Cleanup uses descendants and session
membership, never process names, executable paths or other experiments' domains.
"""

import os
from pathlib import Path
import signal
import subprocess
import time

import psutil


def stop_owned_process(process):
    """Stop this launch's session, including children reparented after its exit."""
    if process is None:
        return []
    try:
        children = psutil.Process(process.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        children = []
    owned = {child.pid: child for child in children}
    # start_new_session makes the launch PID its session ID. That membership
    # survives reparenting; a late descendants() query does not.
    for candidate in psutil.process_iter():
        try:
            if candidate.pid != process.pid and os.getsid(candidate.pid) == process.pid:
                owned[candidate.pid] = candidate
        except (ProcessLookupError, PermissionError):
            continue
    children = list(owned.values())
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
    else:
        for child in children:
            try:
                child.send_signal(signal.SIGINT)
            except psutil.NoSuchProcess:
                pass
    _, alive = psutil.wait_procs(children, timeout=1)
    for child in alive:
        try:
            child.terminate()
        except psutil.NoSuchProcess:
            pass
    _, alive = psutil.wait_procs(alive, timeout=3)
    for child in alive:
        try:
            child.kill()
        except psutil.NoSuchProcess:
            pass
    _, alive = psutil.wait_procs(alive, timeout=2)
    remaining = []
    for child in alive:
        try:
            if child.status() != psutil.STATUS_ZOMBIE:
                remaining.append(child.pid)
        except psutil.NoSuchProcess:
            pass
    return remaining


class OwnedExperiment:
    """Start commands and release only their processes on normal or exceptional exit."""

    def __init__(self):
        self._processes = []
        self.remaining_owned_pids = []

    def __enter__(self):
        return self

    def start(self, command, **kwargs):
        if kwargs.pop('start_new_session', True) is not True:
            raise ValueError('Experiment commands must start a new owned session')
        process = subprocess.Popen(command, start_new_session=True, **kwargs)
        self._processes.append(process)
        return process

    def stop(self):
        remaining = []
        for process in reversed(self._processes):
            remaining.extend(stop_owned_process(process))
        self._processes.clear()
        self.remaining_owned_pids = sorted(set(remaining))
        return self.remaining_owned_pids

    def __exit__(self, exc_type, exc_value, traceback):
        self.stop()


def _gazebo_alive(process):
    try:
        children = psutil.Process(process.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        return False
    for child in children:
        try:
            if child.name() == 'gzserver' and child.status() != psutil.STATUS_ZOMBIE:
                return True
        except psutil.NoSuchProcess:
            continue
    return False


def run_attempt(command, log_path, env=None, timeout_wall_sec=900, cwd=None):
    """Run one command with the wall and owned-Gazebo v2 watchdogs."""
    started = time.monotonic()
    watchdog = None
    last_gazebo_seen = None
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open('x') as log, OwnedExperiment() as experiment:
        process = experiment.start(
            command, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=cwd)
        while process.poll() is None:
            now = time.monotonic()
            remaining = started + timeout_wall_sec - now
            if remaining <= 0:
                watchdog = 'wall_limit'
                break
            if _gazebo_alive(process):
                last_gazebo_seen = now
            elif last_gazebo_seen is not None and now - last_gazebo_seen > 30:
                watchdog = 'gazebo_exited'
                break
            try:
                process.wait(timeout=min(1.0, remaining))
            except subprocess.TimeoutExpired:
                continue
    return {
        'returncode': process.returncode,
        'timed_out': watchdog == 'wall_limit',
        'watchdog': watchdog,
        'remaining_owned_pids': experiment.remaining_owned_pids,
        'wall_sec': round(time.monotonic() - started, 3),
    }


def should_retry(result, *, bridge_goal_seen=False, attempt=1):
    """Allow only the second startup attempt, never a repeat of an observed task."""
    recording = result.get('recording') or {}
    readiness = recording.get('readiness') or {}
    query = recording.get('query') or {}
    began = (
        result.get('passed') or result.get('ready') or readiness.get('passed') or query.get('sent')
        or result.get('target_published') or result.get('goals_published')
        or recording.get('target_poses') or recording.get('goal_poses')
        or result.get('goal_seen_in_bridge_log') or bridge_goal_seen
        or any(event.get('event') in ('DISPATCHING', 'ACCEPTED', 'SUCCEEDED', 'ABORTED')
               for event in recording.get('bridge_events', [])))
    return attempt == 1 and not began and not result.get('remaining_owned_pids')

"""Check pose feedback and capture-to-evaluation boundaries without Gazebo."""

import importlib.util
import json
import math
import io
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml

spec = importlib.util.spec_from_file_location(
    'quality_comparison_runner', Path(__file__).resolve().parents[1] / 'scripts/run_quality_comparison.py')
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def phases():
    return [{'phase': name, 'sim_sec': stamp}
            for name, stamp in zip(runner.PHASES, [100, 130, 145, 165, 180, 270])]


def test_saved_ros_echo_pose_with_trailing_document(tmp_path):
    pose = {'header': {'frame_id': 'world'}, 'child_frame_id': 'base_link',
            'pose': {'pose': {'position': {'x': 4.7, 'y': .37},
                              'orientation': {'x': 0., 'y': 0., 'z': 0., 'w': 1.}}}}
    path = tmp_path / 'pose.yaml'
    path.write_text(yaml.safe_dump(pose) + '\n---\n')
    assert runner.load_pose(path) == (4.7, .37, 0.)
    pose['header']['frame_id'] = 'odom'
    path.write_text(yaml.safe_dump(pose))
    with pytest.raises(ValueError, match='world'):
        runner.load_pose(path)


def test_feedback_reaches_both_saved_pose_directions_with_bounded_commands():
    p0, p1 = (4.7049, .3690, -.2243), (4.5378, 1.0368, -.2925)
    pose = p0
    for target in (p1, p0):
        for _ in range(1200):  # 60 sim seconds, ideal planar plant only.
            vx, vy, angular = runner.velocity_to(pose, target)
            assert math.hypot(vx, vy) <= .120001
            assert abs(angular) <= .250001
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose = (pose[0] + .05 * (c*vx-s*vy), pose[1] + .05 * (s*vx+c*vy),
                    runner.wrap(pose[2] + .05 * angular))
            if runner.at_target(pose, target):
                break
        assert runner.at_target(pose, target)
        assert runner.velocity_to(pose, target) == (0., 0., 0.)


def test_heading_wrap_does_not_command_a_full_rotation():
    velocity = runner.velocity_to((0., 0., math.pi-.02), (0., 0., -math.pi+.02))
    assert velocity == (0., 0., 0.)


def test_reference_backoff_is_fixed_in_world_and_uses_same_heading():
    pose = (4.7, .4, -.22)
    changed = runner.reference_pose(pose, .6)
    assert math.dist(changed[:2], pose[:2]) == pytest.approx(.6)
    assert changed[2] == pose[2]
    assert changed[0] < pose[0]
    for invalid in (-.1, 1.1, float('nan')):
        with pytest.raises(ValueError):
            runner.reference_pose(pose, invalid)


def test_recorded_protocol_accepts_only_complete_fixed_observation_windows():
    assert runner.check_phases(phases())['clear_2'] == 90
    missing = phases()
    missing.pop(4)
    with pytest.raises(ValueError, match='sequence'):
        runner.check_phases(missing)
    repeated = phases()
    repeated.insert(1, repeated[0])
    with pytest.raises(ValueError, match='sequence'):
        runner.check_phases(repeated)
    too_short = phases()
    too_short[-1]['sim_sec'] = 200
    with pytest.raises(ValueError, match='clear_2'):
        runner.check_phases(too_short)
    overtime = phases()
    for row in overtime[2:]:
        row['sim_sec'] += 50
    with pytest.raises(ValueError, match='exceeded'):
        runner.check_phases(overtime)


@pytest.mark.parametrize('failure', [None, 'transition', 'capture'])
@pytest.mark.parametrize('mode', ['automatic', 'natural', 'manual'])
def test_orchestration_closes_bag_before_evaluation_and_never_evaluates_failed_capture(
        tmp_path, monkeypatch, failure, mode):
    from semantic_mapping.offline import assess_natural_recovery
    natural_recovery = mode != 'automatic'
    manual = mode == 'manual'
    repo = tmp_path / 'src/semantic_mapping'
    (repo / 'config/benchmark').mkdir(parents=True)
    (repo / 'semantic_mapping/offline').mkdir(parents=True)
    (repo / 'semantic_mapping/offline/assess_natural_recovery.py').write_text('test snapshot')
    for name in ('semantic_mapping_sim_indoor.yaml', 'fast_lio_sim_pointcloud2.yaml',
                 'benchmark/small_house_manifest.yaml'):
        (repo / 'config' / name).write_text('{}')
    pilot = tmp_path / 'pilot/config'
    pilot.mkdir(parents=True)
    for name in ('reference_pose.yaml', 'perturbed_pose.yaml'):
        (pilot / name).write_text('{}')
    (tmp_path / 'indoor_benchmark_runs/aws_small_house').mkdir(parents=True)
    monkeypatch.setattr(runner, 'REPO', repo)
    monkeypatch.setattr(runner, 'WS', tmp_path)
    monkeypatch.setattr(runner, 'load_pose', lambda path: (4.7, .4, -.2))
    monkeypatch.setenv('ROS_DOMAIN_ID', '216')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    arguments = ['runner', '--pilot', str(pilot.parent)]
    if manual:
        arguments += ['--manual-views']
        monkeypatch.setattr(sys, 'stdin', SimpleNamespace(isatty=lambda: True))
    elif natural_recovery:
        arguments += ['--reference-backoff-m', '.6', '--assess-recovery']
    monkeypatch.setattr(sys, 'argv', arguments)
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(
        init=lambda: None, spin_once=lambda *a, **k: None,
        ok=lambda: True, shutdown=lambda: None))

    class Socket:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def settimeout(self, value): pass
        def connect_ex(self, address): return 1

    monkeypatch.setattr(runner.socket, 'socket', Socket)
    calls = []
    reference = runner.reference_pose((4.7, .4, -.2), .6 if mode == 'natural' else 0.)

    def start(command, **kwargs):
        name = 'bag' if command[1] == 'bag' else 'launch'
        # The recorder's keyboard handler must not consume the operator's Enter.
        assert kwargs.get('stdin') == subprocess.DEVNULL
        calls.append('start_' + name)
        if name == 'launch':
            assert 'navigation_enabled:=false' in command
            assert f'world_init_x:={reference[0]}' in command
        return SimpleNamespace(name=name, poll=lambda: None)

    def execute(command, **kwargs):
        if 'semantic_mapping.offline.validate_quality_budget' in command:
            calls.append('evaluate')
            assert calls.index('stop_bag') < calls.index('stop_launch') < calls.index('check_capture')
            assert command[-2:] == ['--reference-range-compensation-m', '0']

    monkeypatch.setattr(subprocess, 'Popen', start)
    monkeypatch.setattr(subprocess, 'run', execute)
    monkeypatch.setattr(subprocess, 'check_output', lambda *a, **k: 'test source')
    monkeypatch.setattr(runner, 'stop_process', lambda p: calls.append('stop_' + p.name) if p else None)

    def check(run, **kwargs):
        calls.append('check_capture')
        assert kwargs == ({'transition_limit': 180.} if manual else {})
        if failure == 'capture':
            raise ValueError('missing phase')

    monkeypatch.setattr(runner, 'check_capture', check)
    def assess(run, output, **kwargs):
        assert calls[-1] == 'evaluate'
        assert kwargs == ({'cohort_origin': 'transition_to_clear'} if manual else {})
        calls.append('assess')
        return {'verdict': 'NO_CORRECT_REOBSERVATION', 'interpretation': 'test'}
    monkeypatch.setattr(assess_natural_recovery, 'assess', assess)
    timer = iter(range(10000))
    monkeypatch.setattr(runner.time, 'monotonic', lambda: next(timer))
    monkeypatch.setattr(runner.time, 'sleep', lambda seconds: None)

    class Node:
        sim = 100.
        def count_publishers(self, name): return 0
        def wait_ready(self): calls.append('ready')
        def move(self, target):
            calls.append(('move', target))
            if failure == 'transition':
                raise RuntimeError('transition failed')
        def choose_pose(self, prompt, limit):
            assert manual
            calls.append('manual_pose')
            if failure == 'transition':
                raise RuntimeError('manual transition failed')
            return (5., .5, 0.)
        def hold(self, name, target, duration): calls.append(name)
        def mark(self, name): calls.append(name)
        def tick(self): pass
        def send(self): pass
        def stop_motion(self): calls.append('zero')
        def destroy_node(self): pass

    monkeypatch.setattr(runner, 'controller', lambda run: Node())
    if failure:
        with pytest.raises((ValueError, RuntimeError)):
            runner.main()
        assert 'evaluate' not in calls
        assert 'assess' not in calls
    else:
        runner.main()
        assert 'evaluate' in calls
        assert ('assess' in calls) == natural_recovery
        movements = [c[1] for c in calls if isinstance(c, tuple) and c[0] == 'move']
        if manual:
            assert not movements
            assert calls.count('manual_pose') == 3
        else:
            assert movements[0] == movements[-1] == reference
    saved = next((tmp_path / 'indoor_benchmark_runs/aws_small_house').glob('*/run_status.json'))
    assert json.loads(saved.read_text())['status'] == ('failed' if failure else 'completed')
    assert 'stop_bag' in calls and 'stop_launch' in calls


def test_manual_transition_budget_is_explicit_and_does_not_relax_automatic_protocol():
    rows = phases()
    for r in rows[2:]:
        r['sim_sec'] += 80
    with pytest.raises(ValueError, match='exceeded'):
        runner.check_phases(rows)
    assert runner.check_phases(rows, transition_limit=180)['transition_to_oblique'] == 95


def test_manual_selection_leaves_keyboard_in_control_until_enter(monkeypatch):
    calls = []
    node = SimpleNamespace(sim=0., pose=(4., .5, 0.))
    def tick(): node.sim += .2
    node.tick = tick
    node.stop_motion = lambda: calls.append('stop')
    node.send = lambda: calls.append('zero')
    node.settled = lambda pose: True
    responses = iter([False, False, True])
    def entered():
        assert not calls
        return next(responses)
    monkeypatch.setattr(runner, 'operator_entered', entered)
    assert runner.choose_manual_pose(node, 'choose', 10) == node.pose
    assert calls == ['stop', 'zero']


def test_manual_selection_timeout_preserves_failure_instead_of_starting_a_stage(monkeypatch):
    node = SimpleNamespace(sim=0., pose=(4., .5, 0.))
    def tick(): node.sim += 1
    node.tick = tick
    monkeypatch.setattr(runner, 'operator_entered', lambda: False)
    with pytest.raises(RuntimeError, match='budget'):
        runner.choose_manual_pose(node, 'choose', 2)


@pytest.mark.parametrize('text,error', [('', RuntimeError), ('q\n', KeyboardInterrupt)])
def test_manual_input_eof_and_quit_abort_instead_of_marking_a_phase(monkeypatch, text, error):
    monkeypatch.setattr(sys, 'stdin', io.StringIO(text))
    monkeypatch.setattr(runner.select, 'select', lambda *args: ([sys.stdin], [], []))
    with pytest.raises(error):
        runner.operator_entered()

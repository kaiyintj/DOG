from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from semantic_mapping.gazebo.observation import BenchmarkObserver


def make_motion_observer():
    observer = SimpleNamespace(
        recording={'sim_time': 1.0}, case={'motion_revisit': {
            'distance_m': .4, 'turn_rad': 2.0, 'hold_sim_sec': 45.0}},
        latest_rgb=None, output_directory=None,
        motion_publisher=SimpleNamespace(publish=lambda value: None))
    observer._motion_checkpoint = lambda name, pair: BenchmarkObserver._motion_checkpoint(
        observer, name, pair)
    return observer


def motion_pose(x, yaw):
    return {'position': [x, 0, .225],
            'orientation': Rotation.from_euler('z', yaw).as_quat().tolist()}


@pytest.mark.parametrize('real_motion', [True, False])
def test_motion_needs_truth_displacement_and_turn_not_just_commands(real_motion):
    observer = make_motion_observer()
    states = [(1, 0, 0), (2, .41, 0), (5.1, .41, 0), (6, .41, 2.05),
              (51.1, .41, 2.05), (52, .41, 0), (57.1, .41, 0)]
    for stamp, x, yaw in states:
        observer.recording['sim_time'] = stamp
        pair = {'estimate': motion_pose(x, yaw),
                'truth': motion_pose(x if real_motion else 0, yaw if real_motion else 0)}
        observer._paired_pose = lambda: pair
        finished = BenchmarkObserver._motion_step(observer)
    assert finished
    assert observer.recording['motion_observation']['completed'] is real_motion
    checkpoints = observer.recording['motion_observation']['checkpoints']
    hold_start = next(value['sim_sec'] for value in checkpoints if value['name'] == 'away_hold')
    hold_end = next(value['sim_sec'] for value in checkpoints if value['name'] == 'turn_back')
    assert hold_end - hold_start >= 45


def test_motion_stall_terminates_without_claiming_realized_maneuver():
    observer = make_motion_observer()
    observer._paired_pose = lambda: {'truth': motion_pose(0, 0), 'estimate': motion_pose(0, 0)}
    assert BenchmarkObserver._motion_step(observer) is False
    observer.recording['sim_time'] = 47
    assert BenchmarkObserver._motion_step(observer) is True
    assert observer.recording['motion_observation']['completed'] is False
    assert observer.recording['motion_observation']['failed_stage'] == 'drive'


def test_motion_command_cadence_does_not_follow_fast_sensor_callbacks(monkeypatch):
    import semantic_mapping.gazebo.observation as module
    wall = [0.0]
    monkeypatch.setattr(module, 'time', SimpleNamespace(monotonic=lambda: wall[0]))
    observer = make_motion_observer()
    observer.case['motion_revisit']['timeout_wall_sec'] = 1
    observer.recording['motion_observation'] = {'completed': True}
    observer._live_problem = lambda **kwargs: None
    observer._paired_pose = lambda: None
    samples = []

    def spin_once(**kwargs):
        wall[0] += .001  # Continuously queued camera/TF/command callbacks.

    def step():
        samples.append(wall[0])
        return len(samples) == 3

    observer.ros_executor = SimpleNamespace(spin_once=spin_once)
    observer._motion_step = step
    process = SimpleNamespace(poll=lambda: None)
    assert BenchmarkObserver._observe_motion(observer, process, np.eye(4))
    assert min(np.diff(samples)) >= .05 - 1e-9

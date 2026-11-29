"""Exercise OVN approach replacement and guarded spin retries."""

import json
import math
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
import numpy as np
import pytest
from std_msgs.msg import String

from semantic_mapping.runtime.ovn.planning import (
    INSCRIBED, LETHAL, UNKNOWN, Grid, aabb_line_blocked, aabb_surface_distance,
    approach_points, footprint_clear, frontiers)
from semantic_mapping.runtime.ovn.task_manager import TaskManager, angle_difference, bearing


def grid():
    return Grid(np.zeros((120, 120), dtype=np.uint8), np.array([-3., -3.]), .05)


def anchor(shift=0.):
    return {'id': 7, 'centroid': [shift, 0., .5],
            'aabb': [[-.4 + shift, -.4, 0.], [.4 + shift, .4, 1.]]}


def test_approach_prefers_actual_euclidean_surface_distance():
    scene = grid()
    target = anchor()
    robot = [2.5, 0.]
    close = approach_points(scene, robot, target)
    assert all(aabb_surface_distance(p, target['aabb']) <= .75 for p in close)
    assert close == sorted(close, key=lambda point: math.dist(robot, point))

    # Keep farther candidates geometrically visible while marking nearer stops
    # inscribed rather than lethal, so the ray can still reach the target.
    for p in close:
        scene.costs[scene.cell(p)] = INSCRIBED
    farther = approach_points(scene, robot, target)
    assert farther
    assert all(aabb_surface_distance(p, target['aabb']) > .75 for p in farther)


def test_abort_prefers_a_connected_alternate_viewing_side():
    scene = grid()
    target = anchor()
    robot = [1.7, .0]
    old = [1.1, .0]
    choices = approach_points(scene, robot, target, previous=old, other_side=True)
    assert choices
    assert abs(angle_difference(bearing([0, 0], choices[0]), bearing([0, 0], old))) >= math.pi / 4
    scene.costs[:, scene.cell([1.55, 0])[1]] = LETHAL
    assert not approach_points(scene, robot, target, previous=old, other_side=True)
    assert not approach_points(scene, robot, target)


def test_approach_prioritizes_low_cost_within_near_layer():
    scene = grid()
    target = anchor()
    robot = [2.5, 0.]
    original = approach_points(scene, robot, target)
    distant = original[-1]
    for point in original:
        scene.costs[scene.cell(point)] = 128
    scene.costs[scene.cell(distant)] = 127
    preferred = approach_points(scene, robot, target)
    assert preferred
    assert all(scene.cell(point) == scene.cell(distant) for point in preferred)
    scene.costs[scene.cell(distant)] = 128
    assert approach_points(scene, robot, target) == original


@pytest.mark.parametrize('start_cost', [0, INSCRIBED])
def test_frontiers_keep_only_robot_connected_components(start_cost):
    costs = np.full((30, 30), UNKNOWN, dtype=np.uint8)
    costs[2:10, 2:10] = 0
    costs[16:25, 16:25] = 0
    costs[5, 5] = start_cost
    scene = Grid(costs, np.array([0., 0.]), .1)
    result = frontiers(scene, scene.xy((5, 5)))
    assert result
    assert all(np.all(np.asarray(row['point']) < 1.) for row in result)


def test_inflight_exploration_goal_is_canceled_when_blocked():
    node = object.__new__(TaskManager)
    node.sent = object()
    node.frontier = dict(point=[1., .1], center=[1.1, .1])
    node.frontier_visits = []
    node.grid = grid()
    cancellations = []
    node.cancel = lambda *args: cancellations.append(args)
    node.action_step = lambda: None
    node.explore()
    assert cancellations == []
    node.grid.costs[node.grid.cell(node.frontier['point'])] = INSCRIBED
    node.explore()
    assert cancellations == [('EXPLORE', 'explore_goal_blocked')]
    assert node.frontier_visits == [[1.1, .1]]


def test_costmap_checks_external_lethal_line_and_full_footprint():
    scene = grid()
    goal = [1.05, .02]
    scene.costs[scene.cell([.7, .02])] = LETHAL
    assert aabb_line_blocked(scene, goal, anchor()['aabb'])
    square = np.array([[.5, -.2], [.95, -.2], [.95, .2], [.5, .2]])
    assert not footprint_clear(scene, square)
    scene.costs[scene.cell([.7, .02])] = UNKNOWN
    assert not footprint_clear(scene, square[::-1])
    scene.costs[scene.cell([.7, .02])] = 0
    assert footprint_clear(scene, square)


def refresh_node(shift, goal):
    node = object.__new__(TaskManager)
    node.state, node.sequence = 'APPROACH', 3
    node.started, node.time = 0., lambda: 10.
    node.robot = np.array([1.7, 0.])
    node.instance = node.approach_anchor = anchor()
    node.instances = [anchor(shift)]
    node.last_approach = goal
    node.approach_refreshes = 0
    node.approach_abort_retries = 0
    node.approach_published_at = 6.
    node.approach_active = True
    node.approach_refresh = None
    node.grid = grid()
    cancels, launches = [], []
    node.cancel_approach = SimpleNamespace(publish=lambda msg: cancels.append(msg.data))
    node.emit = lambda *args, **kwargs: None
    def approach(**kwargs):
        launches.append(kwargs)
        node.approach_refresh = None
    node.approach = approach
    return node, cancels, launches


def terminal(node, event):
    node.bridge_status(String(data=json.dumps(dict(sequence=node.sequence, event=event))))


@pytest.mark.parametrize(('goal', 'blocked', 'trigger', 'other_side'), [
    ([1.19, 0.], None, 'goal_too_far', False),
    ([1., .02], 'line', 'goal_line_blocked', True),
    ([1., .02], 'goal', 'goal_cost_blocked', False),
])
def test_approach_refresh_waits_for_matching_nav2_terminal(goal, blocked, trigger, other_side):
    node, cancels, launches = refresh_node(0., goal)
    if blocked == 'line':
        node.grid.costs[node.grid.cell([.7, .02])] = LETHAL
    if blocked == 'goal':
        node.grid.costs[node.grid.cell(goal)] = INSCRIBED
    node.refresh_approach()
    node.refresh_approach()
    assert cancels == [3]
    assert node.approach_refresh == trigger
    for sequence, event in ((2, 'CANCELED'), (3, 'CANCEL_ACCEPTED')):
        node.bridge_status(String(data=json.dumps(dict(sequence=sequence, event=event))))
    assert not launches
    node.bridge_status(String(data='{"sequence":3,"event":"CANCELED"}'))
    assert launches == [dict(retry=True, trigger=trigger, other_side=other_side)]
    assert node.approach_abort_retries == 0
    assert node.approach_refreshes == 1
    node.refresh_approach()
    assert cancels == [3]


def test_approach_aabb_change_alone_does_not_refresh_valid_goal():
    node, cancels, _ = refresh_node(-.08, [1., 0.])
    node.refresh_approach()
    assert cancels == []
    assert node.approach_refreshes == 0


def test_approach_refresh_cooldown_and_abort_budgets_are_independent():
    node, cancels, launches = refresh_node(0., [1.19, 0.])
    node.approach_published_at = 6.01
    node.refresh_approach()
    assert cancels == []
    node.approach_published_at = 6.
    node.refresh_approach()
    terminal(node, 'CANCELED')
    assert node.approach_refreshes == 1 and node.approach_abort_retries == 0
    terminal(node, 'ABORTED')
    terminal(node, 'CANCELED')
    assert node.approach_abort_retries == 2 and len(launches) == 3
    rejected = []
    node.reject_instance = lambda reason: rejected.append(reason)
    terminal(node, 'ABORTED')
    assert rejected == ['approach_retry_failed']

    # Even if both failure-driven retries have already been used, the first
    # proactive invalidation still has its own independent allowance.
    node, cancels, launches = refresh_node(0., [1.19, 0.])
    node.approach_abort_retries = 2
    node.refresh_approach()
    terminal(node, 'CANCELED')
    assert cancels == [3] and len(launches) == 1
    assert node.approach_abort_retries == 2 and node.approach_refreshes == 1


def test_new_checked_instance_resets_both_approach_counters():
    node, _, _ = refresh_node(0., [1., 0.])
    node.timing = False
    node.state = 'CHECK'
    node.verify_policy = 'none'
    node.available = lambda: [dict(anchor(), id=9)]
    node.release_cooldowns = lambda: None
    node.approach_refreshes, node.approach_abort_retries = 1, 2
    node.tick()
    assert node.instance['id'] == 9
    assert (node.approach_refreshes, node.approach_abort_retries) == (0, 0)


def test_spin_retry_uses_remaining_angle_and_original_deadline():
    node = object.__new__(TaskManager)
    node.state, node.started, node.verify_started = 'VERIFY_MOVE', 0., 6.
    clock = [10.]
    node.time = lambda: clock[0]
    node.reset_spin()
    node.sent = None
    node.timing = False
    goals, events = [], []
    node.spin_client = SimpleNamespace(
        server_is_ready=lambda: True, send_goal_async=lambda goal: goals.append(goal) or object())
    node.emit = lambda reason, **data: events.append((reason, data))
    node.spin_safety = lambda: 'clear'

    def abort():
        node.sent = None
        node.action_status = GoalStatus.STATUS_ABORTED
        return False

    node.action_step = abort
    assert node.spin_step(1.) is None
    for index in (1, 2, 3):
        clock[0] = 10. + index
        node.spin_progress = index * .1
        node.spin_diagnostic(SimpleNamespace(
            name='behavior_server', msg='Current footprint not available.'))
        verdict = node.spin_step(1.)
    assert verdict == 'spin_aborted'
    assert [g.target_yaw for g in goals] == pytest.approx([1., .9, .8])
    assert [g.time_allowance.sec for g in goals] == [56, 55, 54]
    assert [name for name, _ in events].count('spin_retry') == 2


@pytest.mark.parametrize('health', ['footprint_blocked', 'no_footprint_diagnostic'])
def test_spin_abort_does_not_retry_without_recovery_evidence(health):
    node = object.__new__(TaskManager)
    node.state, node.started = 'LOOK_AROUND', 0.
    node.time = lambda: 12.
    node.sent = None
    node.spin_progress, node.spin_retries, node.spin_deadline = .3, 0, 60.
    node.spin_failed_at = 10.
    node.spin_footprint_unavailable = health != 'no_footprint_diagnostic'
    node.spin_client = SimpleNamespace(server_is_ready=lambda: True)
    node.spin_safety = lambda: 'footprint_blocked'
    node.emit = lambda *args, **kwargs: None
    assert node.spin_step(math.pi) == 'spin_aborted'


@pytest.mark.parametrize(('angle', 'progress'), [(1., .96), (1., 1.1), (-1., -1.1)])
def test_spin_aborted_after_turn_complete_returns_without_retry(angle, progress):
    node = object.__new__(TaskManager)
    node.time = lambda: 12.
    node.sent = object()
    node.spin_progress, node.spin_deadline, node.spin_failed_at = progress, 60., None
    node.spin_footprint_unavailable = False
    events = []
    node.emit = lambda *args, **kwargs: events.append(args)

    def abort():
        node.sent = None
        node.action_status = GoalStatus.STATUS_ABORTED
        return False

    node.action_step = abort
    assert node.spin_step(angle) == 'spin_complete'
    assert node.spin_progress is None and not events


@pytest.mark.parametrize(('yaw_deg', 'accepted'), [(25., True), (24., True), (26., False)])
def test_verify_move_accepts_aborted_spin_when_heading_within_tolerance(yaw_deg, accepted):
    node = object.__new__(TaskManager)
    node.verify_started = 0.
    node.time = lambda: 10.
    node.robot = np.array([0., 0.])
    node.yaw = math.radians(yaw_deg)
    node.verification = dict(viewpoint=[0., 0.], position_reached=True, turn_skipped=False,
                             centroid=[1., 0., .5], request_id='7:1')
    node.verification_turn = -.8
    node.spin_step = lambda angle: 'spin_aborted'
    transitions, failures = [], []
    node.set_state = lambda *args, **kwargs: transitions.append(args)
    node.finish_verification = lambda *args: failures.append(args)
    node.emit = lambda *args, **kwargs: None
    node.verify_move()
    assert bool(transitions) == accepted
    assert failures == ([] if accepted else [('NO_EVIDENCE', 'spin_aborted')])
    if accepted:
        assert transitions[0][0] == 'VERIFY_LOOK'

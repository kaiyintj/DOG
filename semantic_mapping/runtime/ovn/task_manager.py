"""Drive one semantic query through simulation-only Nav2 exploration."""

import json
import math
import os
from pathlib import Path

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PolygonStamped, PoseStamped
from nav2_msgs.action import NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import Log
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, UInt64
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from semantic_mapping.runtime.timing import Timing, manager_tick, stamp_ns

from .planning import (APPROACH_SURFACE_LIMIT, INSCRIBED, Grid, aabb_line_blocked,
                       aabb_surface_distance,
                       approach_points, footprint_clear, frontiers, verification_points)
from .verification import (
    FRAME_COUNT, QUERY_CATEGORIES, VERIFY_POLICIES, WAIT_SIM_SEC, transform, viewpoint_verdict,
)
from .query_parser import load_aliases, parse_query
from .attribute_verification import combined_verdict

VERIFY_STATES = ('VERIFY_MOVE', 'VERIFY_LOOK', 'VERIFY_WAIT')
NON_PERCEPTUAL_FAILURES = {
    'spin_aborted', 'move_failed', 'verification_move_timeout', 'no_viewpoint',
}
TURN_SKIP_ANGLE = math.radians(25.)
COOLDOWN_DISTANCE = 1.
NON_PERCEPTUAL_FAILURE_LIMIT = 3
APPROACH_ABORT_RETRY_LIMIT = 2
APPROACH_REFRESH_LIMIT = 1
APPROACH_REFRESH_DISTANCE = 2.2
APPROACH_REFRESH_COOLDOWN = 4.0
SPIN_RETRY_LIMIT = 2
SPIN_RETRY_WAIT = 1.5


def make_pose(position, angle, stamp, frame):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, position)
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
    return msg


def bearing(start, end):
    return math.atan2(end[1] - start[1], end[0] - start[0])


def angle_difference(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


class TaskManager(Node):
    def __init__(self):
        super().__init__('ovn_task_manager_node')
        self.timing = Timing('task_manager')
        self.look_spin_sent_ns = None
        if self.timing:
            self.create_subscription(Clock, '/clock', self.trace_clock, qos_profile_sensor_data)
        self.explore_enabled = self.declare_parameter('explore_enabled', True).value
        self.frontier_weight = self.declare_parameter('frontier_weight', .05).value
        self.verify_policy = self.declare_parameter('verify_policy', 'none').value
        if self.verify_policy not in VERIFY_POLICIES:
            raise ValueError(f'Unknown verification policy {self.verify_policy}')
        self.verification_partition = self.declare_parameter('verification_partition', 'P0').value
        vocabulary = self.declare_parameter('query_vocabulary', '').value
        self.query_aliases = load_aliases(vocabulary or None)
        self.attribute_query = None
        self.attribute_preload_pending = False
        self.query_id = 0
        self.vocab_category = None
        self.pending_vocab = None
        config = self.declare_parameter('ovn_config', '').value
        self.base_frame = 'base_link'
        if self.verify_policy == 'far':
            params = yaml.safe_load(Path(config).read_text())
            self.camera_matrix = np.asarray(params['camera_k']).reshape(3, 3)
            self.base_frame = params['base_frame']
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.frame = 'odom'
        self.state = 'IDLE'
        self.started = None
        self.category = None
        self.robot = None
        self.grid = None
        self.local_grid = None
        self.local_grid_stamp = 0
        self.footprint = None
        self.instances = []
        self.bad_instances = set()
        self.explore_targets = []
        self.frontier_visits = []
        self.frontier_failures = []
        self.frontier_count = 0
        self.frontier = None
        self.instance = None
        self.last_approach = None
        self.sequence = 0
        self.approach_refreshes = 0
        self.approach_abort_retries = 0
        self.approach_published_at = None
        self.approach_active = False
        self.approach_refresh = None
        self.approach_attempt = 0
        directory = os.environ.get('OVN_APPROACH_RECORD_DIR')
        self.approach_record_dir = Path(directory) if directory else None
        if self.approach_record_dir is not None:
            self.approach_record_dir.mkdir(parents=True, exist_ok=True)
        self.next_instance_check = 0.
        self.sent = self.action_handle = self.result = None
        self.action_status = None
        self.cancel_requested = False
        self.resume = 'CHECK'
        self.spin_progress = None
        self.spin_failed_at = None
        self.spin_footprint_unavailable = False
        self.spin_angle = math.tau
        self.verification_turn = 0.
        self.verification = None
        self.verification_progress = {}
        self.verification_attempt = 0
        self.verify_started = None
        self.stats = {}
        self.peak_instances = 0
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.status = self.create_publisher(String, '/ovn/status', 10)
        self.target = self.create_publisher(PoseStamped, '/query_target_pose', 10)
        self.goal = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cancel_approach = self.create_publisher(
            UInt64, '/nav_goal_bridge/cancel_for_refresh', 10)
        if self.verify_policy != 'none':
            self.verify_requests = self.create_publisher(String, '/ovn/verify_request', 10)
            self.create_subscription(String, '/ovn/verify_result', self.verify_result, 10)
        self.active_query = self.create_publisher(String, '/ovn/active_query', 10)
        self.create_subscription(String, '/ovn/active_query_ack', self.active_query_ack, 10)
        self.create_subscription(String, '/text_query', self.query, 10)
        self.create_subscription(String, '/ovn/instances', self.read_instances, 10)
        self.create_subscription(String, '/ovn/detector_stats', self.read_stats, 10)
        self.create_subscription(String, '/nav_goal_bridge/status', self.bridge_status, 10)
        self.create_subscription(Odometry, '/Odometry', self.odometry, qos_profile_sensor_data)
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', self.costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', self.local_costmap,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            PolygonStamped, '/local_costmap/published_footprint', self.read_footprint, 10)
        self.create_subscription(Log, '/rosout', self.spin_diagnostic, 30)
        self.create_timer(.1, self.tick)
        self.create_timer(2., self.telemetry)

    def time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def trace_clock(self, message):
        self.timing.clock(message.clock)

    def trace_spin_result(self, accepted, status=None):
        if self.look_spin_sent_ns is not None:
            self.timing.emit('look_spin_result', goal_sim_ns=self.look_spin_sent_ns,
                             sim_ns=self.get_clock().now().nanoseconds,
                             accepted=accepted, status=status)
            self.look_spin_sent_ns = None

    def odometry(self, message):
        pose = message.pose.pose
        self.robot = np.array([pose.position.x, pose.position.y])
        self.robot_height = pose.position.z
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        if self.spin_progress is not None:
            self.spin_progress += angle_difference(yaw, self.yaw)
        self.yaw = yaw

    @staticmethod
    def costmap_grid(message):
        meta = message.metadata
        origin = meta.origin.position
        return Grid(np.asarray(message.data, dtype=np.uint8).reshape(meta.size_y, meta.size_x),
                    np.array([origin.x, origin.y]), meta.resolution)

    def costmap(self, message):
        self.grid = self.costmap_grid(message)

    def local_costmap(self, message):
        if message.header.frame_id == self.frame:
            self.local_grid = self.costmap_grid(message)
            self.local_grid_stamp = stamp_ns(message.header.stamp)

    def read_footprint(self, message):
        if message.header.frame_id == self.frame:
            self.footprint = message

    def spin_diagnostic(self, message):
        if (self.spin_progress is not None and message.name == 'behavior_server'
                and message.msg == 'Current footprint not available.'):
            self.spin_footprint_unavailable = True

    def spin_safety(self):
        if self.local_grid is None or self.footprint is None:
            return 'missing_local_costmap_or_footprint'
        now = self.get_clock().now().nanoseconds
        since = round(self.spin_failed_at * 1e9)
        footprint_ns = stamp_ns(self.footprint.header.stamp)
        if (not since <= self.local_grid_stamp <= now or now - self.local_grid_stamp > 750_000_000
                or not since <= footprint_ns <= now or now - footprint_ns > 600_000_000):
            return 'stale_local_costmap_or_footprint'
        try:
            sample = self.tf.lookup_transform(self.frame, self.base_frame,
                                              Time.from_msg(self.footprint.header.stamp))
            latest = self.tf.lookup_transform(self.frame, self.base_frame, Time())
        except TransformException:
            return 'footprint_tf_unavailable'
        tf_ns = stamp_ns(latest.header.stamp)
        if not footprint_ns <= tf_ns <= now or now - tf_ns > 350_000_000:
            return 'stale_robot_tf'
        points = np.asarray([[p.x, p.y, p.z] for p in self.footprint.polygon.points])
        if len(points) < 3:
            return 'invalid_footprint'
        old_pos, old_rot = transform(sample)
        pos, rotation = transform(latest)
        polygon = (rotation.apply(old_rot.inv().apply(points - old_pos)) + pos)[:, :2]
        if not footprint_clear(self.local_grid, polygon):
            return 'footprint_blocked'
        return 'clear'

    def read_instances(self, message):
        self.instances = json.loads(message.data)
        self.peak_instances = max(self.peak_instances, len(self.instances))

    def read_stats(self, message):
        self.stats = json.loads(message.data)

    def emit(self, reason, **extra):
        now = self.time()
        data = dict(state=self.state, reason=reason, stamp=now,
                    elapsed=now - self.started if self.started is not None else 0.,
                    instances=len(self.instances), frontiers=self.frontier_count)
        if self.verify_policy != 'none':
            context = self.verification or {}
            data.update(verify_policy=self.verify_policy, instance_id=context.get('instance_id'),
                        viewpoint=context.get('viewpoint'),
                        viewpoint_index=context.get('viewpoint_index'),
                        full_view=context.get('full_view'), verdict=context.get('verdict'),
                        turn_skipped=context.get('turn_skipped'),
                        cooldown_count=context.get('cooldown_count'))
        data.update(extra)
        body = json.dumps(data)
        self.status.publish(String(data=body))
        if reason != 'telemetry':
            self.get_logger().info(body)

    def set_state(self, state, reason, **data):
        self.state = state
        self.emit(reason, **data)

    def telemetry(self):
        self.emit('telemetry', snapshot=self.instances, detector=self.stats,
                  peak_instances=self.peak_instances, exploration_goals=len(self.explore_targets))

    def query(self, message):
        try:
            parsed = parse_query(message.data, self.query_aliases)
        except (ValueError, TypeError) as exc:
            self.emit('unsupported_query', query=message.data, detail=str(exc))
            return
        if parsed.dimensions and (self.verify_policy != 'static'
                                  or self.verification_partition != 'P0'):
            self.emit('unsupported_query', query=message.data,
                      detail='attribute query requires Static-P0')
            return
        dynamic = parsed.category not in QUERY_CATEGORIES
        if dynamic and self.verify_policy != 'none' and self.verification_partition != 'P0':
            self.emit('unsupported_query', query=message.data, detail='new category requires P0')
            return
        if self.state not in ('IDLE', 'DONE') or self.sent is not None:
            return
        if self.state == 'DONE':
            # Completed query only: reuse immutable base-category InstanceMap, reset query budgets.
            self.bad_instances.clear()
            self.verification_progress.clear()
            self.explore_targets.clear()
            self.frontier_visits.clear()
            self.frontier_failures.clear()
            self.frontier_count, self.frontier = 0, None
            self.instance = self.verification = self.last_approach = None
            self.approach_active = False
            self.approach_refresh = None
            self.approach_refreshes = self.approach_abort_retries = 0
            self.next_instance_check = 0.
            self.spin_angle = math.tau
            self.reset_spin()
        self.query_id += 1
        self.category, self.started = parsed.category, self.time()
        self.attribute_query = parsed.as_dict() if parsed.dimensions else None
        self.attribute_preload_pending = bool(self.attribute_query)
        # Legacy queries keep exactly the dormant default vocabulary, unless a previous
        # extended query changed it; then require acknowledged restoration.
        switch = dynamic or self.vocab_category not in (None, *QUERY_CATEGORIES)
        if switch:
            self.pending_vocab = dict(query_id=self.query_id, category=self.category)
            self.vocab_category = 'pending'  # force restore even after missing/late ACK
            self.set_state('WAIT_VOCAB', 'query_received', query=message.data.strip().lower(),
                           parsed_query=parsed.as_dict(), query_id=self.query_id)
        else:
            self.set_state('LOOK_AROUND', 'query_received', query=message.data.strip().lower(),
                           parsed_query=parsed.as_dict(), query_id=self.query_id)
        if switch or self.attribute_query:
            notice = dict(parsed.as_dict(), query_id=self.query_id,
                          preload_attribute_encoder=bool(self.attribute_query),
                          preload_only=not switch)
            self.active_query.publish(String(data=json.dumps(notice)))

    def active_query_ack(self, message):
        data = json.loads(message.data)
        if data.get('attribute_preload_done'):
            if data['query_id'] == self.query_id and self.attribute_preload_pending:
                self.attribute_preload_pending = False
                self.emit('attribute_preload_done', query_id=self.query_id, ready=data['ready'])
            return
        if self.state != 'WAIT_VOCAB' or self.pending_vocab is None:
            return
        if any(data.get(k) != self.pending_vocab[k] for k in ('query_id', 'category')):
            return
        self.pending_vocab = None
        if not data.get('ready'):
            self.set_state('DONE', 'vocabulary_unavailable', category=self.category)
            return
        self.vocab_category = data['category']
        self.set_state('LOOK_AROUND', 'active_query_ready', category=self.category,
                       query_id=self.query_id, v0_words=data.get('v0_words'),
                       attribute_words_in_v0=data.get('attribute_words_in_v0'))

    def available(self):
        return sorted((item for item in self.instances if item['category'] == self.category
                       and item['publishable'] and item['id'] not in self.bad_instances
                       and self.verification_progress.get(item['id'], {}).get(
                           'cooldown_position') is None),
                      key=lambda item: math.dist(self.robot, item['centroid'][:2]))

    def release_cooldowns(self):
        for instance_id, progress in self.verification_progress.items():
            position = progress['cooldown_position']
            if position is None or math.dist(self.robot, position) < COOLDOWN_DISTANCE:
                continue
            progress['cooldown_position'] = None
            if self.verify_policy == 'static':
                # The new CHECK occurs at a different stationary observation position.
                progress['previous_viewpoint'] = None
            self.emit('verification_cooldown_released', instance_id=instance_id,
                      cooldown_count=progress['cooldown_count'], cooldown_position=position,
                      robot_position=self.robot.tolist(), viewpoint=None, viewpoint_index=None,
                      full_view=None, turn_skipped=None, verdict=None)

    def clear_action(self):
        self.sent = self.action_handle = self.result = None
        self.cancel_requested = False

    def action_step(self):
        if self.sent is None:
            return None
        if self.action_handle is None and self.sent.done():
            self.action_handle = self.sent.result()
            if not self.action_handle.accepted:
                if self.timing:
                    self.trace_spin_result(False)
                self.clear_action()
                return False
            self.result = self.action_handle.get_result_async()
        if self.action_handle is not None:
            if self.state == 'CANCEL' and not self.cancel_requested:
                self.action_handle.cancel_goal_async()
                self.cancel_requested = True
            if self.result.done():
                status = self.result.result().status
                self.action_status = status
                if self.timing:
                    self.trace_spin_result(True, status)
                succeeded = status == GoalStatus.STATUS_SUCCEEDED
                self.clear_action()
                return succeeded
        return None

    def cancel(self, resume, reason):
        self.reset_spin()
        self.resume = resume
        if self.sent is None:
            if resume == 'VERIFY_MOVE':
                self.finish_verification('NO_EVIDENCE', 'verification_move_timeout')
            elif resume == 'DONE':
                self.finish_exploration('time_budget')
            else:
                self.set_state(resume, reason)
        else:
            self.set_state('CANCEL', reason, resume=resume)

    def reset_spin(self):
        self.spin_progress = None
        self.spin_failed_at = None
        self.spin_footprint_unavailable = False

    def spin_step(self, angle):
        """Retry only a footprint-unavailable Nav2 abort after fresh collision checks."""
        now = self.time()
        if self.spin_progress is None:
            if abs(angle) <= .01:
                return 'spin_complete'
            self.spin_progress, self.spin_retries = 0., 0
            self.spin_deadline = min(now + 60., self.started + 240.)
            if self.state == 'VERIFY_MOVE':
                self.spin_deadline = min(self.spin_deadline, self.verify_started + 60.)
        if self.sent is not None:
            result = self.action_step()
            if result is None:
                return None
            if result:
                self.reset_spin()
                return 'spin_complete'
            if self.action_status != GoalStatus.STATUS_ABORTED:
                self.emit('spin_failed', remaining_rad=angle - self.spin_progress,
                          safety='action_not_aborted')
                self.reset_spin()
                return 'spin_aborted'
            self.spin_failed_at = now
        remaining = angle - self.spin_progress
        retry = self.spin_failed_at is not None
        if retry and (remaining * angle <= 0.0 or abs(remaining) <= .05):
            self.reset_spin()
            return 'spin_complete'
        allowance = self.spin_deadline - now
        reason = None
        if allowance <= 0. or not self.spin_client.server_is_ready():
            reason = 'budget_or_server_unavailable'
        elif retry:
            health = (self.spin_safety() if self.spin_footprint_unavailable
                      else 'no_footprint_diagnostic')
            if self.spin_retries >= SPIN_RETRY_LIMIT:
                reason = 'retry_limit'
            elif health != 'clear':
                if health != 'footprint_blocked' and now - self.spin_failed_at < SPIN_RETRY_WAIT:
                    return None
                reason = health
        if reason:
            self.emit('spin_failed', remaining_rad=remaining, safety=reason,
                      retries=self.spin_retries)
            self.reset_spin()
            return 'spin_aborted'
        goal = Spin.Goal()
        goal.target_yaw = remaining
        goal.time_allowance = Duration(seconds=allowance).to_msg()
        self.action_status = None
        self.spin_failed_at = None
        self.spin_footprint_unavailable = False
        self.sent = self.spin_client.send_goal_async(goal)
        if retry:
            self.spin_retries += 1
            self.emit('spin_retry', radians=remaining, retry=self.spin_retries,
                      allowance_sec=allowance)
        else:
            if self.timing and self.state == 'LOOK_AROUND':
                self.look_spin_sent_ns = self.get_clock().now().nanoseconds
            self.emit('spin_sent', radians=remaining)
        return None

    def spin(self):
        result = self.spin_step(self.spin_angle)
        if result is not None:
            reason = 'spin_complete' if result == 'spin_complete' else 'look_spin_aborted'
            self.set_state('CHECK', reason)

    def start_verification(self):
        instance_id = self.instance['id']
        progress = self.verification_progress.setdefault(
            instance_id, dict(viewpoint_count=0, previous_viewpoint=None,
                              cooldown_count=0, cooldown_position=None, attribute_failures=0))
        self.verification_attempt += 1
        self.verification = dict(
            instance_id=instance_id, category=self.instance['category'],
            centroid=self.instance['centroid'], aabb=self.instance['aabb'],
            request_id=f'{instance_id}:{self.verification_attempt}', query_id=self.query_id,
            viewpoint_index=progress['viewpoint_count'] + 1, viewpoint=None, full_view=None,
            cooldown_count=progress['cooldown_count'],
        )
        if getattr(self, 'attribute_query', None):
            self.verification['attribute_query'] = self.attribute_query
        self.verify_started = self.time()
        self.set_state('VERIFY_MOVE', 'verification_started',
                       centroid=self.instance['centroid'], category=self.instance['category'],
                       request_id=self.verification['request_id'])

    def next_viewpoint(self):
        previous = self.verification_progress[self.instance['id']]['previous_viewpoint']
        if self.verify_policy == 'static':
            if previous is None:
                return self.robot.tolist(), None
            return None
        camera = None
        if self.verify_policy == 'far':
            try:
                base_from_camera = self.tf.lookup_transform(
                    self.base_frame, 'camera_color_optical_frame', Time())
                camera = self.robot_height, transform(base_from_camera), self.camera_matrix
            except TransformException:
                self.emit('verification_camera_tf_unavailable')
        points = verification_points(self.grid, self.robot, self.instance, self.verify_policy,
                                     previous, camera)
        return points[0] if points else None

    def verify_move(self):
        context = self.verification
        if self.time() - self.verify_started >= 60.:
            self.cancel('VERIFY_MOVE', 'verification_move_timeout')
            return
        if context['viewpoint'] is None:
            choice = self.next_viewpoint()
            if choice is None:
                self.finish_verification('NO_EVIDENCE', 'no_viewpoint')
                return
            point, full = choice
            context.update(viewpoint=point, full_view=full)
            if self.verify_policy == 'static':
                context['position_reached'] = True
            else:
                angle = bearing(point, context['centroid'][:2])
                message = NavigateToPose.Goal()
                message.pose = make_pose([*point, 0.], angle, self.get_clock().now().to_msg(),
                                         self.frame)
                self.sent = self.nav_client.send_goal_async(message)
            self.emit('verification_viewpoint_selected', request_id=context['request_id'])
        if not context.get('position_reached'):
            result = self.action_step()
            if result is None:
                return
            if not result:
                self.finish_verification('NO_EVIDENCE', 'move_failed')
                return
            # G1's Nav2 checker completes on position alone. Finish the goal yaw here.
            context['position_reached'] = True
        if 'turn_skipped' not in context:
            angle = bearing(self.robot, context['centroid'][:2])
            self.verification_turn = angle_difference(angle, self.yaw)
            context['turn_skipped'] = (self.verify_policy in ('static', 'near')
                                       and abs(self.verification_turn) <= TURN_SKIP_ANGLE)
        if not context['turn_skipped']:
            result = self.spin_step(self.verification_turn)
            if result is None:
                return
            if result == 'spin_aborted':
                residual = angle_difference(bearing(self.robot, context['centroid'][:2]), self.yaw)
                if abs(residual) > TURN_SKIP_ANGLE:
                    self.finish_verification('NO_EVIDENCE', 'spin_aborted')
                    return
                self.emit('verification_turn_tolerance_accepted', residual_rad=residual,
                          request_id=context['request_id'])
        context['settle_start'] = self.time()
        self.set_state('VERIFY_LOOK', 'verification_viewpoint_reached',
                       request_id=context['request_id'])

    def verify_look(self):
        context = self.verification
        # Wait outside VERIFY_WAIT so a cold start cannot consume the frame budget.
        if self.attribute_preload_pending or self.time() - context['settle_start'] < 1.:
            return
        context['request_stamp'] = self.time()
        request = {key: context[key] for key in
                   ('request_id', 'query_id', 'instance_id', 'category', 'centroid', 'aabb')}
        if 'attribute_query' in context:
            request['attribute_query'] = context['attribute_query']
        self.set_state('VERIFY_WAIT', 'verification_requested', request_id=context['request_id'])
        self.verify_requests.publish(String(data=json.dumps(request)))

    def verify_result(self, message):
        data = json.loads(message.data)
        if self.state != 'VERIFY_WAIT' or data['request_id'] != self.verification['request_id']:
            return
        # Older requests and fixtures did not carry query_id.
        if (('query_id' in self.verification or 'query_id' in data)
                and data.get('query_id') != self.query_id):
            return
        now = self.time()
        if now - self.started >= 240.:
            self.finish_verification('NO_EVIDENCE', 'exploration_budget_elapsed')
            self.finish_exploration('time_budget')
        elif now - self.verification['request_stamp'] >= WAIT_SIM_SEC:
            self.finish_verification('NO_EVIDENCE', 'wait_timeout')
        else:
            frames = data['frames']
            query = self.verification.get('attribute_query')
            if query:
                verdict = combined_verdict(frames, query)
                self.verification['attribute_summary'] = verdict
                self.finish_verification(
                    verdict['verdict'], verdict['failure_reason'] or 'frame_verdict', frames)
            elif len(frames) != FRAME_COUNT:
                self.finish_verification('NO_EVIDENCE', 'incomplete_frames', frames)
            else:
                self.finish_verification(viewpoint_verdict(frames), 'frame_verdict', frames)

    def finish_verification(self, verdict, detail, frames=()):
        context = self.verification
        progress = self.verification_progress[context['instance_id']]
        failure_class = None
        if detail in NON_PERCEPTUAL_FAILURES:
            failure_class = 'non_perceptual'
            progress['cooldown_count'] += 1
            context['cooldown_count'] = progress['cooldown_count']
        elif detail in ('frame_verdict', 'incomplete_frames', 'category_rejected',
                        'category_no_evidence',
                        'attribute_rejected', 'attribute_no_evidence') and verdict != 'ACCEPT':
            failure_class = 'perceptual'
        context['verdict'] = verdict
        self.emit('verification_decision', detail=detail, failure_class=failure_class,
                  query_id=context.get('query_id'), request_id=context['request_id'],
                  category=context['category'], centroid=context['centroid'],
                  reached_pose=self.robot.tolist() if 'settle_start' in context else None,
                  duration_sim_sec=self.time() - self.verify_started,
                  margins=[frame['margin'] for frame in frames],
                  frame_verdicts=[frame['verdict'] for frame in frames],
                  **({'attribute_summary': context.get('attribute_summary'),
                      'attribute_frame_votes': [frame.get('attribute_votes') for frame in frames]}
                     if context.get('attribute_query') else {}))
        if detail == 'exploration_budget_elapsed':
            return
        if failure_class == 'non_perceptual':
            if progress['cooldown_count'] >= NON_PERCEPTUAL_FAILURE_LIMIT:
                self.reject_instance('verification_unreachable')
            else:
                position = self.robot.tolist()
                progress['cooldown_position'] = position
                self.set_state('CHECK', 'verification_cooldown_entered', detail=detail,
                               cooldown_position=position, request_id=context['request_id'])
            return
        progress['viewpoint_count'] += 1
        progress['previous_viewpoint'] = context['viewpoint']
        if verdict == 'ACCEPT':
            self.approach()
        elif detail in ('attribute_rejected', 'attribute_no_evidence'):
            progress['attribute_failures'] = progress.get('attribute_failures', 0) + 1
            if progress['attribute_failures'] >= 2:
                self.reject_instance(detail)
            else:
                # First attribute failure only: revisit after independent >=1m displacement.
                position = self.robot.tolist()
                progress['cooldown_position'] = position
                self.set_state('CHECK', 'verification_cooldown_entered', detail=detail,
                               cooldown_position=position, request_id=context['request_id'])
        elif progress['viewpoint_count'] < 2:
            self.start_verification()
        else:
            reason = 'verification_rejected' if verdict == 'REJECT' else 'verification_no_evidence'
            self.reject_instance(reason)

    def candidate_frontier(self):
        items = frontiers(self.grid, self.robot, self.frontier_weight)
        self.frontier_count = len(items)
        for item in items:
            center = item['center']
            if any(math.dist(center, p) < .4 for p in self.frontier_visits):
                continue
            if any(math.dist(center, p) < .4 and failures >= 3
                   for p, failures in self.frontier_failures):
                continue
            return item
        return None

    def explore(self):
        if self.sent is None:
            self.frontier = self.candidate_frontier()
            if self.frontier is None:
                self.finish_exploration('no_frontiers')
                return
            point = self.frontier['point']
            message = NavigateToPose.Goal()
            message.pose = make_pose([*point, 0.], bearing(self.robot, point),
                                     self.get_clock().now().to_msg(), self.frame)
            self.sent = self.nav_client.send_goal_async(message)
            self.explore_targets.append(point)
            self.emit('explore_goal_sent', frontier=self.frontier)
            return
        if (self.frontier is not None
                and self.grid.cost(self.grid.cell(self.frontier['point'])) >= INSCRIBED):
            self.frontier_visits.append(self.frontier['center'])
            self.cancel('EXPLORE', 'explore_goal_blocked')
            return
        result = self.action_step()
        if result is None:
            return
        center = self.frontier['center']
        if result:
            self.frontier_visits.append(center)
            self.spin_angle = math.pi
            self.set_state('LOOK_AROUND', 'explore_goal_reached', frontier=self.frontier)
            return
        index = next((i for i, (p, _) in enumerate(self.frontier_failures)
                      if math.dist(center, p) < .4), None)
        if index is None:
            self.frontier_failures.append((center, 1))
            failures = 1
        else:
            p, count = self.frontier_failures[index]
            failures = count + 1
            self.frontier_failures[index] = p, failures
        self.emit('frontier_blacklisted' if failures >= 3 else 'explore_goal_failed',
                  frontier=self.frontier, failures=failures)

    def latest_anchor(self):
        return next((node for node in self.instances if node['id'] == self.instance['id']), None)

    def can_retry_approach(self):
        return (self.approach_abort_retries < APPROACH_ABORT_RETRY_LIMIT
                and self.time() < self.started + 240.)

    def refresh_approach(self):
        now = self.time()
        if (not self.approach_active or self.approach_refresh
                or self.approach_refreshes >= APPROACH_REFRESH_LIMIT
                or now >= self.started + 240.
                or now - self.approach_published_at < APPROACH_REFRESH_COOLDOWN):
            return
        anchor = self.latest_anchor()
        if (anchor is None
                or math.dist(self.robot, anchor['centroid'][:2]) >= APPROACH_REFRESH_DISTANCE):
            return
        reasons = []
        if self.grid.cost(self.grid.cell(self.last_approach)) >= INSCRIBED:
            reasons.append('goal_cost_blocked')
        if aabb_surface_distance(self.last_approach, anchor['aabb']) > APPROACH_SURFACE_LIMIT:
            reasons.append('goal_too_far')
        if aabb_line_blocked(self.grid, self.last_approach, anchor['aabb']):
            reasons.append('goal_line_blocked')
        if reasons and approach_points(self.grid, self.robot, anchor, previous=self.last_approach,
                                       other_side='goal_line_blocked' in reasons):
            self.approach_refresh = '+'.join(reasons)
            self.approach_refreshes += 1
            self.cancel_approach.publish(UInt64(data=self.sequence))
            self.emit('approach_refresh_requested', sequence=self.sequence,
                      trigger=self.approach_refresh, instance_id=self.instance['id'])

    def approach(self, retry=False, *, trigger=None, other_side=False):
        grid = self.grid
        anchor = (self.latest_anchor() or self.approach_anchor) if retry else self.instance
        choices = approach_points(grid, self.robot, anchor,
                                  previous=self.last_approach if retry else None,
                                  other_side=other_side)
        candidate_count = len(choices)
        self.approach_attempt += 1
        point = choices[0] if choices else None
        stamp = self.get_clock().now().to_msg()
        if self.approach_record_dir is not None:
            np.savez_compressed(
                self.approach_record_dir / f'approach_{self.approach_attempt:03d}.npz',
                costs=grid.costs, origin=grid.origin, resolution=grid.resolution,
                candidate_count=candidate_count, available_count=len(choices),
                selected_approach_xy=point if point is not None else [],
                instance_id=self.instance['id'], retry=retry,
                sim_ns=stamp.sec * 1_000_000_000 + stamp.nanosec,
            )
        if not choices:
            self.reject_instance('no_approach_goal')
            return
        angle = bearing(point, anchor['centroid'][:2])
        self.sequence += 1
        self.approach_published_at = self.time()
        self.approach_active = False
        self.approach_refresh = None
        self.approach_anchor = anchor
        self.last_approach = point
        self.set_state('APPROACH', 'approach_published', sequence=self.sequence,
                       instance=self.instance, anchor_aabb=anchor['aabb'], approach=point,
                       retry=retry, refresh_trigger=trigger,
                       approach_attempt=self.approach_attempt,
                       approach_candidate_count=candidate_count)
        self.target.publish(make_pose(self.instance['centroid'], 0., stamp, self.frame))
        self.goal.publish(make_pose([*point, 0.], angle, stamp, self.frame))

    def reject_instance(self, reason):
        self.bad_instances.add(self.instance['id'])
        self.set_state('CHECK', reason, instance_id=self.instance['id'])

    def bridge_status(self, message):
        data = json.loads(message.data)
        if self.state != 'APPROACH' or data['sequence'] != self.sequence:
            return
        event = data['event']
        if event == 'ACCEPTED':
            self.approach_active = True
        elif self.approach_refresh and event in ('CANCELED', 'SUCCEEDED', 'ABORTED'):
            if self.time() < self.started + 240.:
                self.approach(retry=True, trigger=self.approach_refresh,
                              other_side=event == 'ABORTED'
                              or 'goal_line_blocked' in self.approach_refresh)
            elif event == 'SUCCEEDED':
                self.set_state('DONE', 'navigation_succeeded', sequence=self.sequence)
            else:
                self.reject_instance('approach_retry_failed')
        elif event == 'SUCCEEDED':
            self.set_state('DONE', 'navigation_succeeded', sequence=self.sequence)
        elif event in ('ABORTED', 'CANCELED'):
            if self.can_retry_approach():
                self.approach_abort_retries += 1
                self.approach(retry=True, trigger=event.lower(), other_side=event == 'ABORTED')
            else:
                self.reject_instance('approach_retry_failed')

    def finish_exploration(self, detail):
        reason = ('no_approach_goal_after_blacklist'
                  if self.bad_instances and detail != 'time_budget' else 'exploration_exhausted')
        self.set_state('DONE', reason, detail=detail,
                       blacklisted_instances=len(self.bad_instances))

    @manager_tick
    def tick(self):
        if self.state in ('IDLE', 'DONE') or self.robot is None or self.grid is None:
            return
        if self.state == 'APPROACH':
            self.refresh_approach()
            return
        if self.state == 'WAIT_VOCAB':
            if self.time() - self.started >= WAIT_SIM_SEC:
                self.pending_vocab = None
                self.set_state('DONE', 'vocabulary_ack_timeout', category=self.category)
            return
        self.release_cooldowns()
        if self.state == 'CANCEL':
            if self.action_step() is not None:
                if self.resume == 'DONE':
                    self.finish_exploration('time_budget')
                elif self.resume == 'VERIFY_MOVE':
                    detail = ('exploration_budget_elapsed' if self.time() - self.started >= 240.
                              else 'verification_move_timeout')
                    self.finish_verification('NO_EVIDENCE', detail)
                    if detail == 'exploration_budget_elapsed':
                        self.finish_exploration('time_budget')
                else:
                    self.set_state(self.resume, 'exploration_canceled')
            return
        if self.time() - self.started >= 240.:
            if self.state in VERIFY_STATES:
                self.finish_verification('NO_EVIDENCE', 'exploration_budget_elapsed')
            if self.sent is not None or self.spin_progress is not None:
                self.cancel('DONE', 'exploration_budget_elapsed')
            else:
                self.finish_exploration('time_budget')
            return
        if self.state in ('LOOK_AROUND', 'EXPLORE') and self.time() >= self.next_instance_check:
            self.next_instance_check = self.time() + 1.
            if self.available() and (self.state != 'LOOK_AROUND' or
                                     self.sent is not None or self.spin_progress is not None):
                self.cancel('CHECK', 'publishable_instance_detected')
                return
        if self.state == 'LOOK_AROUND':
            self.spin()
        elif self.state == 'CHECK':
            items = self.available()
            if items:
                self.instance = items[0]
                self.approach_refreshes = 0
                self.approach_abort_retries = 0
                if self.verify_policy == 'none':
                    self.approach()
                else:
                    self.start_verification()
            elif not self.explore_enabled:
                self.finish_exploration('explore_disabled')
            else:
                self.set_state('EXPLORE', 'no_publishable_instance')
        elif self.state == 'EXPLORE':
            self.explore()
        elif self.state == 'VERIFY_MOVE':
            self.verify_move()
        elif self.state == 'VERIFY_LOOK':
            self.verify_look()
        elif self.state == 'VERIFY_WAIT' and (
                self.time() - self.verification['request_stamp'] >= WAIT_SIM_SEC):
            self.finish_verification('NO_EVIDENCE', 'wait_timeout')


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

import numpy as np
from collections import deque
from builtin_interfaces.msg import Time as TimeMsg
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, Header

from semantic_mapping.runtime.ga_bsvm_node import (
    GABsvmNode,
    query_goal_yaw,
    scale_camera_matrix,
)
from semantic_mapping.runtime.voxel_map import VoxelMap


class FakeApproachMap:
    voxel_size = 0.1

    def __init__(self, class_count=3):
        self.class_count = class_count
        self.voxels = {}
        self._probabilities = {}
        self._confidences = {}

    def add(self, key, position, class_index, confidence=0.8):
        probabilities = np.zeros(self.class_count, dtype=np.float32)
        probabilities[class_index] = 1.0
        self.voxels[key] = {
            'weight_sum': 3.0,
            'pos': np.asarray(position, dtype=np.float32),
        }
        self._probabilities[key] = probabilities
        self._confidences[key] = confidence

    def get_probabilities(self, key):
        return self._probabilities[key]

    def get_confidence(self, key):
        return self._confidences[key]

    def get_voxel_indices(self, position):
        return tuple(np.floor(np.asarray(position) / self.voxel_size).astype(int))


class CapturingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def make_approach_node(robot_position):
    node = object.__new__(GABsvmNode)
    node.voxel_map = FakeApproachMap()
    node.query_min_weight_sum = 2.0
    node.query_approach_min_confidence = 0.25
    node.query_approach_min_distance_m = 1.5
    node.query_approach_radius_m = 2.5
    node.query_approach_distance_m = 2.0
    node.query_robot_distance_weight = 0.0
    node.query_require_safe_approach = True
    node.query_prefer_robot_side = True
    node.query_require_robot_side = True
    node.query_same_side_min_cosine = 0.0
    node.query_require_robot_pose_for_approach = True
    node.semantic_cost_dict = {0: 0, 1: 100, 2: -1}
    node.traversable_class_ids = frozenset({0})
    node.get_robot_position = lambda: robot_position
    node.get_logger = lambda: type(
        'Logger',
        (),
        {
            'info': lambda self, message: None,
            'warn': lambda self, message: None,
        },
    )()
    return node


def make_candidate(index, x, y, score, evidence=2.0):
    return {
        'key': (index, 0, 0),
        'pos': np.array([x, y, 0.5], dtype=np.float32),
        'similarity': score,
        'class_probability': score,
        'score': score,
        'evidence': evidence,
    }


def make_costmap_node(robot_position):
    node = object.__new__(GABsvmNode)
    node.voxel_map = VoxelMap(
        voxel_size=1.0,
        K=2,
        evidence_decay=1.0,
        max_frame_evidence=1.0,
    )
    node.cost_map_size_m = 10.0
    node.cost_map_origin_x = -5.0
    node.cost_map_origin_y = -5.0
    node.costmap_min_confidence = 0.0
    node.costmap_robot_clearance_m = 0.1
    node.costmap_min_height_m = -0.6
    node.costmap_max_height_m = 1.0
    node.semantic_cost_dict = {0: 0, 1: 100}
    node.current_goal_key = None
    node.odom_frame = 'odom'
    node.costmap_tf_warned = False
    node.semantic_cost_pub = CapturingPublisher()
    node.map_pub = None
    node.get_robot_position = lambda: robot_position
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type(
            'Now', (), {'to_msg': lambda self: TimeMsg()})()},
    )()
    warnings = []
    node.get_logger = lambda: type(
        'Logger',
        (),
        {
            'info': lambda self, message: None,
            'warn': lambda self, message: warnings.append(message),
        },
    )()
    return node, warnings


def test_costmap_clears_last_obstacle_after_pruning():
    node, _ = make_costmap_node(np.zeros(3))
    node.map_pub = CapturingPublisher()
    node.voxel_map.update(
        np.asarray([[2.1, 0.1, 0.1]]), np.ones(1),
        np.asarray([[0.0, 6.0]]), timestamp_sec=1.0)
    assert node.publish_semantic_costmap()
    assert 100 in node.semantic_cost_pub.messages[-1].data

    removed = node.voxel_map.prune(
        12.0, dynamic_class_ids=[1], dynamic_ttl_sec=10.0)
    assert removed['total'] == 1
    assert node.publish_semantic_costmap()
    cleared = node.semantic_cost_pub.messages[-1]
    assert len(node.semantic_cost_pub.messages) == 2
    assert 100 not in cleared.data
    assert -1 in cleared.data
    assert cleared.data == node.map_pub.messages[-1].data


def test_delayed_tf_entropy_retains_observation_time():
    from types import SimpleNamespace
    from semantic_mapping.runtime.active_perception_node import is_sample_fresh

    node, _ = make_costmap_node(np.zeros(3))
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=13_000_000_000, to_msg=lambda: TimeMsg(sec=13)))
    node.pub_entropy_data = CapturingPublisher()
    node.retry_pending_query = lambda: None
    node.entropy_publish_every_n_processed = 1
    node.cloud_publish_stride = 100
    node.fused_frame_count = 0
    node.latest_fused_observation_ns = None
    frame = {
        'points': np.asarray([[0.1, 0.1, 0.1]]),
        'stamp_msg': TimeMsg(sec=10),
        'source_id': ('camera', 9_980_000_000),
        'reliability': np.ones(1),
        'logits': np.asarray([[0.0, 6.0]]),
        'features': None, 'colors': None, 'processed_count': 1,
    }
    node.pending_tf_frames = deque([{
        'queued_at_ns': 10_100_000_000,
        'target_frame': 'odom', 'source_frame': 'base_link',
        'stamp': frame['stamp_msg'],
        'frame_data': frame,
    }])
    node.tf_retry_max_age_sec = 3.0
    node.tf_queue_drop_count = 0
    node.consecutive_tf_drops = 0
    node._transform_semantic_points = lambda points, *args: points
    node.retry_pending_tf_frames()

    assert node.tf_queue_drop_count == 0
    stamp = node.pub_entropy_data.messages[-1].header.stamp
    assert stamp == frame['stamp_msg']
    assert not is_sample_fresh(13.0, stamp.sec + stamp.nanosec / 1e9, 2.5)


def test_camera_matrix_scales_to_runtime_image_resolution():
    camera_matrix = np.array([
        [600.0, 0.0, 320.0],
        [0.0, 620.0, 240.0],
        [0.0, 0.0, 1.0],
    ])

    scaled = scale_camera_matrix(camera_matrix, 640, 480, 424, 240)

    np.testing.assert_allclose(
        scaled,
        [
            [397.5, 0.0, 212.0],
            [0.0, 310.0, 120.0],
            [0.0, 0.0, 1.0],
        ],
    )


def make_motion_node(samples=()):
    node = object.__new__(GABsvmNode)
    node.imu_buffer = deque(samples, maxlen=1000)
    node.imu_acceleration_scale = 1.0
    node.imu_window_sec = 0.15
    node.motion_angular_scale = 2.0
    node.motion_accel_scale = 3.0
    node.motion_min_reliability = 0.2
    node.motion_missing_reliability = 0.2
    node.imu_gravity = 9.81
    node.imu_missing_warned = False
    node.imu_match_count = 0
    node.imu_miss_count = 0
    messages = {'info': [], 'warn': []}
    node.get_logger = lambda: type(
        'Logger',
        (),
        {
            'info': lambda self, message: messages['info'].append(message),
            'warn': lambda self, message: messages['warn'].append(message),
        },
    )()
    return node, messages


def test_imu_callback_converts_livox_g_to_si_acceleration():
    node, _ = make_motion_node()
    node.imu_acceleration_scale = 9.80665
    message = Imu()
    message.header.stamp.sec = 10
    message.linear_acceleration.z = 1.0

    node.imu_callback(message)

    stamp_ns, angular_norm, acceleration_norm = node.imu_buffer[-1]
    assert stamp_ns == 10_000_000_000
    assert angular_norm == 0.0
    assert acceleration_norm == 9.80665


def test_missing_imu_motion_reliability_fails_closed():
    node, messages = make_motion_node()
    stamp = TimeMsg(sec=10, nanosec=0)

    reliability, angular_rms, acceleration_deviation = (
        node.compute_motion_reliability(stamp))

    assert reliability == 0.2
    assert angular_rms == 0.0
    assert acceleration_deviation == 0.0
    assert node.imu_miss_count == 1
    assert len(messages['warn']) == 1


def test_unaligned_imu_samples_are_not_treated_as_fully_reliable():
    node, _ = make_motion_node([(1_000_000_000, 0.0, 9.81)])

    reliability, _, _ = node.compute_motion_reliability(
        TimeMsg(sec=10, nanosec=0))

    assert reliability == 0.2
    assert node.imu_match_count == 0


def test_nonfinite_imu_sample_fails_closed_without_entering_buffer():
    node, _ = make_motion_node()
    message = Imu()
    message.header.stamp.sec = 10
    message.angular_velocity.x = float('nan')
    message.linear_acceleration.z = 9.81

    node.imu_callback(message)
    reliability, _, _ = node.compute_motion_reliability(
        TimeMsg(sec=10, nanosec=0))

    assert len(node.imu_buffer) == 0
    assert reliability == 0.2


def test_semantic_costmap_filters_height_relative_to_robot_base():
    node, _ = make_costmap_node(np.array([0.0, 0.0, 1.0]))
    points = np.array([
        [2.1, 0.1, 0.1],   # obstacle center z=0.5, relative height=-0.5
        [3.1, 0.1, 2.1],   # obstacle center z=2.5, relative height=1.5
    ], dtype=np.float32)
    obstacle_logits = np.array([[0.0, 6.0], [0.0, 6.0]], dtype=np.float32)
    node.voxel_map.update(points, np.ones(2), obstacle_logits)

    assert node.publish_semantic_costmap() is True
    assert len(node.semantic_cost_pub.messages) == 1
    grid = node.semantic_cost_pub.messages[0]
    low_key = node.voxel_map.get_voxel_indices(points[0])
    high_key = node.voxel_map.get_voxel_indices(points[1])
    low_index = (low_key[1] + 5) * 10 + low_key[0] + 5
    high_index = (high_key[1] + 5) * 10 + high_key[0] + 5
    assert grid.data[low_index] == 100
    assert grid.data[high_index] == -1


def test_semantic_costmap_fails_closed_without_robot_tf():
    node, warnings = make_costmap_node(None)
    node.voxel_map.update(
        np.array([[2.1, 0.1, 0.1]], dtype=np.float32),
        np.ones(1),
        np.array([[0.0, 6.0]], dtype=np.float32),
    )

    assert node.publish_semantic_costmap() is False
    assert node.semantic_cost_pub.messages == []
    assert node.costmap_tf_warned is True
    assert warnings


def test_periodic_voxel_prune_uses_ros_time_and_robot_position():
    calls = []

    class FakePrunableMap:
        voxels = {}

        def prune(self, now_sec, **kwargs):
            calls.append((now_sec, kwargs))
            return {
                'dynamic_ttl': 0,
                'stale_ttl': 0,
                'distance': 0,
                'max_count': 0,
                'total': 0,
                'remaining': 0,
            }

    node = object.__new__(GABsvmNode)
    node.voxel_map = FakePrunableMap()
    node.dynamic_class_ids = {3, 4}
    node.dynamic_voxel_ttl_sec = 10.0
    node.voxel_ttl_sec = 300.0
    node.voxel_prune_radius_m = 30.0
    node.voxel_max_count = 250000
    node.current_goal_key = None
    robot_position = np.array([1.0, 2.0, 0.5])
    node.get_robot_position = lambda: robot_position
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type(
            'Now', (), {'nanoseconds': 42_500_000_000})()},
    )()
    node.get_logger = lambda: type(
        'Logger', (), {'info': lambda self, message: None})()

    node.prune_voxel_map()

    assert len(calls) == 1
    assert calls[0][0] == 42.5
    assert calls[0][1]['dynamic_class_ids'] == {3, 4}
    np.testing.assert_allclose(calls[0][1]['center'], robot_position)


def test_unverified_projection_calibration_suppresses_navigation_pose():
    node = object.__new__(GABsvmNode)
    node.projection_calibration_verified = False
    node.last_query_text = 'white truck'
    warnings = []
    node.get_logger = lambda: type(
        'Logger', (), {'warn': lambda self, message: warnings.append(message)})()

    published = node._publish_query_goal({}, 5, 'segformer')

    assert published is False
    assert warnings
    assert '标定' in warnings[0]


def test_simulation_goal_heading_follows_approach_path_when_requested():
    object_pos = np.array([1.29, 0.04, 0.15], dtype=np.float32)
    goal_pos = np.array([2.25, 0.15, -0.05], dtype=np.float32)
    robot_position = np.zeros(3, dtype=np.float32)

    target_facing = query_goal_yaw(
        object_pos, goal_pos, robot_position=robot_position, face_target=True)
    approach_facing = query_goal_yaw(
        object_pos, goal_pos, robot_position=robot_position, face_target=False)

    assert abs(target_facing) > 2.5
    assert abs(approach_facing) < 0.2


def test_person_query_rejects_wall_sized_cluster():
    node = object.__new__(GABsvmNode)
    node.query_max_candidates = 100
    node.query_cluster_radius_m = 0.25
    node.query_cluster_min_voxels = 3
    node.query_cluster_min_evidence = 3.0
    node.query_cluster_support_weight = 0.08
    node.query_distance_weight = 0.0
    node.query_class_max_extent_m = [100.0, 100.0, 100.0, 1.5, 5.0, 100.0]
    node.get_robot_position = lambda: None

    person = [
        make_candidate(0, 0.0, 0.0, 0.70),
        make_candidate(1, 0.1, 0.0, 0.72),
        make_candidate(2, 0.2, 0.0, 0.71),
    ]
    wall = [
        make_candidate(10 + index, 2.0 + 0.2 * index, 0.0, 0.80)
        for index in range(12)
    ]

    selected = node.select_query_cluster(person + wall, query_class_idx=3)

    assert selected is not None
    assert selected['voxel_count'] == 3
    assert selected['pos'][0] < 1.0


def test_query_tries_next_same_class_cluster_when_first_has_no_approach():
    node = make_approach_node(np.array([0.0, 0.0, 0.0]))
    node.query_max_candidates = 100
    node.query_cluster_radius_m = 0.5
    node.query_cluster_min_voxels = 1
    node.query_cluster_min_evidence = 1.0
    node.query_cluster_support_weight = 0.0
    node.query_distance_weight = 0.0
    node.query_class_max_extent_m = [3.0, 3.0, 3.0]

    first = make_candidate(1, 4.0, 0.0, 0.95)
    second = make_candidate(2, 8.0, 0.0, 0.80)
    # Only the lower-ranked object has a same-side traversable approach voxel.
    node.voxel_map.add((60, 0, 0), [6.0, 0.0, 0.0], 0)

    selected = node.select_query_cluster(
        [first, second], query_class_idx=1)
    assert selected is node._last_query_clusters[0]
    assert selected['key'] == first['key']

    node.projection_calibration_verified = True
    attempts = []

    def publish_if_approachable(
        candidate, query_class_idx, query_source, approach_decision,
    ):
        attempts.append(candidate['key'])
        assert approach_decision.succeeded
        return True

    node._publish_query_goal = publish_if_approachable

    assert node._try_ranked_query_goals(
        selected, query_class_idx=1, query_source='segformer')
    assert attempts == [second['key']]


def test_failed_candidate_does_not_publish_target_pose():
    node = make_approach_node(np.array([0.0, 0.0, 0.0]))
    node.projection_calibration_verified = True
    node.last_query_text = 'car'
    node.last_query_color = None
    node.odom_frame = 'odom'
    node.query_face_target = True
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type(
            'Now',
            (),
            {'to_msg': lambda self: TimeMsg(), 'nanoseconds': 1_000_000_000},
        )()},
    )()
    node.query_target_pub = CapturingPublisher()
    node.goal_pub = CapturingPublisher()
    selected = {
        'pos': np.array([4.0, 0.0, 0.0], dtype=np.float32),
        'score': 0.9,
        'similarity': 0.9,
        'class_probability': 0.9,
        'color_score': 0.0,
        'color_support_ratio': 0.0,
        'voxel_count': 1,
        'evidence': 3.0,
    }

    assert not node._publish_query_goal(selected, 1, 'segformer')
    assert node.query_target_pub.messages == []
    assert node.goal_pub.messages == []


def test_ranked_query_keeps_all_failed_candidate_poses_unpublished():
    node = make_approach_node(np.array([0.0, 0.0, 0.0]))
    node.projection_calibration_verified = True
    node.last_query_text = 'car'
    node.last_query_color = None
    node.odom_frame = 'odom'
    node.query_face_target = True
    node.query_fallback_max_attempts = 2
    node.query_max_candidates = 100
    node.query_cluster_radius_m = 0.5
    node.query_cluster_min_voxels = 1
    node.query_cluster_min_evidence = 1.0
    node.query_cluster_support_weight = 0.0
    node.query_distance_weight = 0.0
    node.query_class_max_extent_m = [3.0, 3.0, 3.0]
    node.query_target_pub = CapturingPublisher()
    node.goal_pub = CapturingPublisher()
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type(
            'Now',
            (),
            {'to_msg': lambda self: TimeMsg(), 'nanoseconds': 1_000_000_000},
        )()},
    )()
    first = make_candidate(1, 4.0, 0.0, 0.95)
    second = make_candidate(2, 8.0, 0.0, 0.80)
    selected = node.select_query_cluster(
        [first, second], query_class_idx=1)

    assert not node._try_ranked_query_goals(
        selected, query_class_idx=1, query_source='segformer')
    assert node.query_target_pub.messages == []
    assert node.goal_pub.messages == []


def test_simulation_fallback_keeps_standoff_distance():
    node = object.__new__(GABsvmNode)
    node.voxel_map = VoxelMap(K=6)
    node.query_min_weight_sum = 2.0
    node.query_approach_min_distance_m = 0.6
    node.query_approach_radius_m = 1.5
    node.query_approach_distance_m = 1.0
    node.query_require_safe_approach = False
    node.semantic_cost_dict = {0: 0, 1: 100, 2: 100, 3: 100, 4: 100, 5: -1}
    node.traversable_class_ids = frozenset({0})
    node.get_robot_position = lambda: np.array([0.0, 0.0, 0.0])
    node.get_logger = lambda: type(
        'Logger', (), {'warn': lambda self, message: None})()

    _, goal = node.find_approach_goal(
        np.array([3.0, 0.0, 1.0], dtype=np.float32), query_class_idx=3)

    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0], atol=1e-6)


def test_approach_goal_uses_named_road_class_after_vocab_reordering():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.traversable_class_ids = frozenset({1})
    node.semantic_cost_dict = {0: 100, 1: 0, 2: -1}
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 1)
    node.voxel_map.add((0, 0, 0), [0.0, 0.0, 0.0], 0)

    _, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=0)

    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0], atol=1e-6)


def test_approach_goal_prefers_robot_side_over_far_side():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0, confidence=0.3)
    node.voxel_map.add((-20, 0, 0), [-2.0, 0.0, 0.0], 0, confidence=1.0)
    node.voxel_map.add((0, 0, 0), [0.0, 0.0, 0.0], 1)

    _, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0], atol=1e-6)
    assert node._last_approach_was_safe is True


def test_approach_goal_rejects_low_confidence_road_argmax():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.voxel_map.add(
        (20, 0, 0), [2.0, 0.0, 0.0], 0, confidence=0.1)

    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key is None
    assert goal is None
    assert node._last_approach_was_safe is False


def test_indoor_approach_rejects_furniture_labelled_as_floor():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.query_approach_robot_height_m = 0.0
    node.query_approach_ground_tolerance_m = 0.1
    node.voxel_map = VoxelMap(voxel_size=0.1, K=3, evidence_decay=1.0)
    # Same XY, same confident floor posterior: the old height cost preferred
    # the furniture return closer to the body over the genuine ground return.
    node.voxel_map.update(
        np.repeat([[2.0, 0.0, -0.225], [2.0, 0.0, 0.05]], 3, axis=0),
        np.ones(6), np.tile([12.0, 0.0, 0.0], (6, 1)),
        timestamp_sec=1.0)

    old_key, _ = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)
    assert old_key == (20, 0, 0)
    node.query_approach_robot_height_m = 0.225
    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key == (20, 0, -3)
    np.testing.assert_allclose(goal, [2.05, 0.05, -0.25], atol=1e-6)
    assert node._last_approach_diagnostics['ground_height_rejected'] == 1


def test_indoor_ground_band_follows_robot_height_in_odom():
    for odom_z_shift in (0.0, 7.0):
        node = make_approach_node(np.array([4.0, 0.0, odom_z_shift]))
        node.query_approach_robot_height_m = 0.225
        node.query_approach_ground_tolerance_m = 0.1
        ground_z = odom_z_shift - 0.225
        # Preserve ground centers within the quantization band on either side;
        # reject equally confident floor labels just outside that band.
        for index, delta in enumerate((-0.099, 0.099, -0.101, 0.101)):
            node.voxel_map.add(
                (20, index, 0), [2.0, 0.0, ground_z + delta], 0)

        snapshot = node._build_query_approach_snapshot()

        assert [voxel.key for voxel in snapshot.voxels] == [
            (20, 0, 0), (20, 1, 0)]
        assert snapshot.filtered_diagnostics['ground_height_rejected'] == 2


def test_approach_without_configured_robot_height_keeps_existing_behavior():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.query_approach_robot_height_m = 0.0
    node.query_approach_ground_tolerance_m = 0.1
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0)

    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key == (20, 0, 0)
    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0])
    assert node._last_approach_diagnostics['ground_height_rejected'] == 0


def test_school_parking_regression_avoids_goal_behind_yellow_vehicle():
    node = make_approach_node(np.array([5.03, -2.40, 0.0]))
    object_position = np.array([1.86, -4.29, 0.0])
    node.voxel_map.add(
        (-2, -49, 0), [-0.15, -4.85, 0.0], 0, confidence=1.0)
    node.voxel_map.add(
        (30, -26, 0), [3.0, -2.6, 0.0], 0, confidence=0.5)
    node.voxel_map.add((19, -43, 0), object_position, 1)

    _, goal = node.find_approach_goal(object_position, query_class_idx=1)

    np.testing.assert_allclose(goal, [3.0, -2.6, 0.0], atol=1e-6)


def test_approach_goal_rejects_only_far_side_candidate():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.voxel_map.add((-20, 0, 0), [-2.0, 0.0, 0.0], 0)
    node.voxel_map.add((0, 0, 0), [0.0, 0.0, 0.0], 1)

    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key is None
    assert goal is None
    assert node._last_approach_was_safe is False


def test_approach_goal_leaves_route_selection_to_nav2():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    diagonal_y = np.sqrt(4.0 - 1.5 ** 2)
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0, confidence=1.0)
    node.voxel_map.add(
        (15, 13, 0), [1.5, diagonal_y, 0.0], 0, confidence=0.3)
    node.voxel_map.add((30, 0, 0), [3.0, 0.0, 0.0], 1)
    node.voxel_map.add((0, 0, 0), [0.0, 0.0, 0.0], 1)

    _, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0], atol=1e-6)


def test_approach_goal_allows_obstacle_on_direct_route():
    node = make_approach_node(np.array([4.0, 0.0, 0.0]))
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0)
    node.voxel_map.add((30, 0, 0), [3.0, 0.0, 0.0], 1)

    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key == (20, 0, 0)
    np.testing.assert_allclose(goal, [2.0, 0.0, 0.0])
    assert 'direct_path_rejected' not in node._last_approach_diagnostics


def test_approach_goal_requires_robot_pose_when_configured():
    node = make_approach_node(None)
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0)

    key, goal = node.find_approach_goal(
        np.array([0.0, 0.0, 0.0]), query_class_idx=1)

    assert key is None
    assert goal is None


def test_pending_tf_frame_is_fused_after_transform_arrives():
    node = object.__new__(GABsvmNode)
    frame_data = {'points': np.array([[1.0, 2.0, 3.0]])}
    node.pending_tf_frames = deque([{
        'queued_at_ns': 1_000_000_000,
        'target_frame': 'odom',
        'source_frame': 'base_link',
        'stamp': object(),
        'frame_data': frame_data,
    }])
    node.tf_retry_max_age_sec = 2.5
    node.tf_queue_drop_count = 0
    node.consecutive_tf_drops = 1
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type('Now', (), {'nanoseconds': 2_000_000_000})()},
    )()
    node.get_logger = lambda: type(
        'Logger', (), {'info': lambda self, message: None})()
    node._transform_semantic_points = (
        lambda points, target, source, stamp: points + 1.0)
    fused = []
    node._fuse_projected_semantic_frame = (
        lambda data, points: fused.append((data, points)))

    node.retry_pending_tf_frames()

    assert len(node.pending_tf_frames) == 0
    assert len(fused) == 1
    np.testing.assert_allclose(fused[0][1], [[2.0, 3.0, 4.0]])
    assert node.consecutive_tf_drops == 0


def test_pending_tf_frame_expires_without_latest_tf_fallback():
    node = object.__new__(GABsvmNode)
    node.pending_tf_frames = deque([{
        'queued_at_ns': 1_000_000_000,
        'target_frame': 'odom',
        'source_frame': 'base_link',
        'stamp': object(),
        'frame_data': {'points': np.zeros((1, 3))},
    }])
    node.tf_retry_max_age_sec = 2.5
    node.tf_queue_drop_count = 0
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type('Now', (), {'nanoseconds': 4_000_000_000})()},
    )()
    node.get_logger = lambda: type(
        'Logger', (), {'warn': lambda self, message: None})()
    node._transform_semantic_points = lambda *args: (_ for _ in ()).throw(
        AssertionError('expired frames must not be transformed'))

    node.retry_pending_tf_frames()

    assert len(node.pending_tf_frames) == 0
    assert node.tf_queue_drop_count == 1


def test_pending_tf_retry_does_not_block_newer_transform():
    node = object.__new__(GABsvmNode)
    node.pending_tf_frames = deque([
        {
            'queued_at_ns': 1_000_000_000,
            'target_frame': 'odom',
            'source_frame': 'base_link',
            'stamp': 'missing',
            'frame_data': {'points': np.array([[1.0, 0.0, 0.0]])},
        },
        {
            'queued_at_ns': 1_100_000_000,
            'target_frame': 'odom',
            'source_frame': 'base_link',
            'stamp': 'ready',
            'frame_data': {'points': np.array([[2.0, 0.0, 0.0]])},
        },
    ])
    node.tf_retry_max_age_sec = 2.5
    node.tf_queue_drop_count = 0
    node.consecutive_tf_drops = 2
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type('Now', (), {'nanoseconds': 2_000_000_000})()},
    )()
    node.get_logger = lambda: type(
        'Logger', (), {'info': lambda self, message: None})()

    def transform(points, target, source, stamp):
        if stamp == 'missing':
            raise LookupError('historical transform is unavailable')
        return points + 1.0

    node._transform_semantic_points = transform
    fused = []
    node._fuse_projected_semantic_frame = (
        lambda data, points: fused.append(points))

    node.retry_pending_tf_frames()
    node.retry_pending_tf_frames()

    assert len(node.pending_tf_frames) == 1
    np.testing.assert_allclose(fused, [[[3.0, 1.0, 1.0]]])


def test_fusion_uses_sensor_observation_time_and_retries_pending_query():
    updates = []
    retries = []

    class FakeMap:
        def update(self, **kwargs):
            updates.append(kwargs)
            return 1, 0

        def get_visualization_clouds(self):
            return [], []

    node = object.__new__(GABsvmNode)
    node.voxel_map = FakeMap()
    node.entropy_publish_every_n_processed = 2
    node.cloud_publish_stride = 2
    node.fused_frame_count = 0
    node.retry_pending_query = lambda: retries.append(True)
    frame_data = {
        'reliability': np.ones(1),
        'logits': np.asarray([[1.0, 0.0]]),
        'features': None,
        'colors': None,
        'stamp_msg': TimeMsg(sec=12, nanosec=500_000_000),
        'source_id': ('camera', 12_480_000_000),
        'processed_count': 1,
        'total_points': 1,
        'motion_reliability': 1.0,
        'angular_rms': 0.0,
        'acceleration_deviation': 0.0,
    }

    node._fuse_projected_semantic_frame(
        frame_data, np.asarray([[1.0, 2.0, 3.0]]))

    assert updates[0]['timestamp_sec'] == 12.5
    assert updates[0]['source_id'] == ('camera', 12_480_000_000)
    assert retries == [True]


def test_fusion_rejects_missing_observation_time():
    node = object.__new__(GABsvmNode)
    node.voxel_map = type(
        'Map', (), {'update': lambda self, **kwargs: (_ for _ in ()).throw(
            AssertionError('missing sensor time must not update the map'))})()
    node.get_logger = lambda: type(
        'Logger', (), {'warn': lambda self, message: None})()
    frame_data = {'stamp_msg': TimeMsg()}

    assert not node._fuse_projected_semantic_frame(
        frame_data, np.asarray([[1.0, 2.0, 3.0]]))


def make_clocked_fusion_node():
    from types import SimpleNamespace
    from message_filters import ApproximateTimeSynchronizer, SimpleFilter
    from rclpy.clock import ROSClock, JumpThreshold
    from rclpy.duration import Duration
    from rclpy.time_source import TimeSource
    from rosgraph_msgs.msg import Clock
    from tf2_ros import Buffer

    clock = ROSClock()
    source = TimeSource()
    source.attach_clock(clock)
    source.ros_time_is_active = True
    source.clock_callback(Clock(clock=TimeMsg(sec=10)))
    node = object.__new__(GABsvmNode)
    node.voxel_map = VoxelMap(K=2, evidence_decay=1.0)
    node.get_clock = lambda: clock
    node.get_logger = lambda: SimpleNamespace(warn=lambda msg: None, info=lambda msg: None)
    node.tf_buffer = Buffer()
    node.pending_tf_frames = deque()
    node.ts = ApproximateTimeSynchronizer([SimpleFilter() for _ in range(3)], 10, .2)
    node.imu_buffer = deque()
    node.latest_observation_ns = node.latest_fused_observation_ns = None
    node._last_query_retry_map_revision = node._last_query_retry_time_sec = None
    node.entropy_publish_every_n_processed = 1
    node.cloud_publish_stride = 100
    node.fused_frame_count = 0
    node.odom_frame = 'odom'
    node.pub_entropy_data = CapturingPublisher()
    node.retry_pending_query = lambda: None
    node.consecutive_tf_drops = node.tf_queue_drop_count = 0
    node.tf_retry_max_age_sec = 3.0
    handle = clock.create_jump_callback(
        JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                      on_clock_change=False), post_callback=node._on_clock_jump)
    return node, source, handle


def fusion_frame(cloud_ns, source_ns, points):
    return {
        'points': points,
        'stamp_msg': TimeMsg(sec=cloud_ns // 10**9, nanosec=cloud_ns % 10**9),
        'source_id': ('camera', source_ns),
        'reliability': np.ones(len(points)),
        'logits': np.tile([6.0, 0.0], (len(points), 1)),
        'features': None, 'colors': None, 'processed_count': 1,
    }


def test_confirmed_ros_clock_restart_clears_old_tf_queue_and_source_history():
    from geometry_msgs.msg import TransformStamped
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock

    node, source, handle = make_clocked_fusion_node()
    point = np.array([[0.01, 0.01, 0.01]])
    try:
        node.voxel_map.update(point, [1.0], [6.0, 0.0], timestamp_sec=1.0,
                              source_id=('camera', 1_000_000_000))
        node._fuse_projected_semantic_frame(
            fusion_frame(10_000_000_000, 10_000_000_000, point), point)
        node.pending_tf_frames.append({'old_clock_frame': True})
        transform = TransformStamped()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'lidar'
        transform.header.stamp = TimeMsg(sec=1)
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform(transform, 'test')
        transform.child_frame_id = 'camera'
        node.tf_buffer.set_transform_static(transform, 'test')
        before = node.voxel_map.voxels[(0, 0, 0)]['alpha'].copy()

        source.clock_callback(Clock(clock=TimeMsg(sec=1)))

        assert node.pending_tf_frames == deque()
        assert node.latest_observation_ns is node.latest_fused_observation_ns is None
        assert 'source_history' not in node.voxel_map.voxels[(0, 0, 0)]
        np.testing.assert_array_equal(node.voxel_map.voxels[(0, 0, 0)]['alpha'], before)
        assert not node.tf_buffer.can_transform('odom', 'lidar', Time(nanoseconds=10**9))
        assert node.tf_buffer.can_transform('odom', 'camera', Time(nanoseconds=10**9))
        published = len(node.pub_entropy_data.messages)
        node.publish_entropy_data()
        assert len(node.pub_entropy_data.messages) == published

        assert node._fuse_projected_semantic_frame(
            fusion_frame(1_000_000_000, 1_000_000_000, point), point)
        voxel = node.voxel_map.voxels[(0, 0, 0)]
        assert voxel['last_decay_at_sec'] == 1.0
        assert np.isclose(voxel['weight_sum'], 3.0)
        assert node.latest_fused_observation_ns == 1_000_000_000
    finally:
        handle.unregister()


def test_clock_restart_releases_full_synchronizer_queue_and_old_imu():
    from message_filters import ApproximateTimeSynchronizer, SimpleFilter
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image

    node, source, handle = make_clocked_fusion_node()
    inputs = [SimpleFilter() for _ in range(3)]
    node.ts = ApproximateTimeSynchronizer(inputs, 10, .2)
    matched = []
    node.ts.registerCallback(lambda *messages: matched.append(messages))
    try:
        source.clock_callback(Clock(clock=TimeMsg(sec=100)))
        for index in range(10):
            inputs[0].signalMessage(Image(header=Header(
                stamp=TimeMsg(sec=99, nanosec=index * 50_000_000))))
        node.imu_buffer.append((99.0, np.zeros(3), np.zeros(3)))
        assert len(node.ts.queues[0]) == 10

        source.clock_callback(Clock(clock=TimeMsg(sec=1)))

        assert all(not queue for queue in node.ts.queues)
        assert not node.imu_buffer
        for stamp in (1, 2, 3):
            for stream in inputs:
                stream.signalMessage(Image(header=Header(stamp=TimeMsg(sec=stamp))))
        assert [messages[0].header.stamp.sec for messages in matched] == [1, 2, 3]
    finally:
        handle.unregister()


def test_lagging_ros_clock_does_not_reset_source_history_during_tf_retry():
    from geometry_msgs.msg import TransformStamped
    from rosgraph_msgs.msg import Clock

    node, source, handle = make_clocked_fusion_node()
    point = np.array([[0.01, 0.01, 0.01]])
    try:
        for nanosec in (0, 80_000_000):
            transform = TransformStamped()
            transform.header.frame_id = 'odom'
            transform.child_frame_id = 'lidar'
            transform.header.stamp = TimeMsg(sec=10, nanosec=nanosec)
            transform.transform.rotation.w = 1.0
            node.tf_buffer.set_transform(transform, 'test')
            ns = 10_000_000_000 + nanosec
            node._fuse_projected_semantic_frame(fusion_frame(ns, ns, point), point)
        voxel = node.voxel_map.voxels[(0, 0, 0)]
        before = voxel['alpha'].copy()
        pending = fusion_frame(10_040_000_000, 10_000_000_000, point)
        node.pending_tf_frames.append({
            'queued_at_ns': 10_000_000_000, 'target_frame': 'odom',
            'source_frame': 'lidar', 'stamp': pending['stamp_msg'], 'frame_data': pending,
        })
        waiting = {'another_pending_frame': True}
        node.pending_tf_frames.append(waiting)

        source.clock_callback(Clock(clock=TimeMsg(sec=10, nanosec=40_000_000)))
        node.retry_pending_tf_frames()

        np.testing.assert_array_equal(voxel['alpha'], before)
        assert voxel['observation_count'] == 2
        assert voxel['source_history']['camera']['stamps'] == [10_000_000_000, 10_080_000_000]
        assert node.latest_observation_ns == node.latest_fused_observation_ns == 10_080_000_000
        assert node.pending_tf_frames == deque([waiting])
    finally:
        handle.unregister()


def test_duplicate_source_does_not_refresh_published_entropy_or_bypass_ordering():
    from threading import Lock
    from rosgraph_msgs.msg import Clock
    from semantic_mapping.runtime.active_perception_node import (
        ActivePerceptionNode, stale_required_inputs,
    )

    node, source, handle = make_clocked_fusion_node()
    node.voxel_map = VoxelMap(K=2)
    point = np.array([[0.01, 0.01, 0.01]])
    receiver = object.__new__(ActivePerceptionNode)
    receiver.odom_frame = 'odom'
    receiver.state_lock = Lock()
    try:
        node._fuse_projected_semantic_frame(
            fusion_frame(10_000_000_000, 10_000_000_000, point), point)
        source.clock_callback(Clock(clock=TimeMsg(sec=12, nanosec=520_000_000)))
        node.voxel_map.prune(12.5)
        before = node.voxel_map.voxels[(0, 0, 0)]['alpha'].copy()
        revision = node.voxel_map.revision
        assert not node._fuse_projected_semantic_frame(
            fusion_frame(10_040_000_000, 10_000_000_000, point), point)

        assert len(node.pub_entropy_data.messages) == 1
        receiver.entropy_cb(node.pub_entropy_data.messages[-1])
        assert stale_required_inputs(
            12.52, 12.5, receiver.cloud_stamp_sec, 12.5, 2.5, 2.5, 2.5
        ) == ('entropy_cloud',)
        np.testing.assert_array_equal(node.voxel_map.voxels[(0, 0, 0)]['alpha'], before)
        assert node.voxel_map.revision == revision
        assert node.latest_observation_ns == 10_040_000_000
        assert node.latest_fused_observation_ns == 10_000_000_000

        # An independent source between the two clouds is still an old cloud.
        assert not node._fuse_projected_semantic_frame(
            fusion_frame(10_020_000_000, 10_020_000_000, point), point)
        assert node.latest_observation_ns == 10_040_000_000
        assert len(node.pub_entropy_data.messages) == 1
    finally:
        handle.unregister()


def test_dropped_and_duplicate_frames_do_not_consume_publication_cadence():
    node, source, handle = make_clocked_fusion_node()
    node.semantic_backend = 'segformer'
    point = np.array([[.01, .01, .01]])
    node.entropy_publish_every_n_processed = 2
    node.cloud_publish_stride = 3
    node.pub_semantic = CapturingPublisher()
    node.pub_uncertainty = CapturingPublisher()
    try:
        for processed_count, stamp in ((1, 10_000_000_000), (4, 10_200_000_000),
                                       (7, 10_400_000_000)):
            frame = fusion_frame(stamp, stamp, point)
            frame.update(processed_count=processed_count, total_points=1,
                         motion_reliability=1.0, angular_rms=0.0,
                         acceleration_deviation=0.0)
            assert node._fuse_projected_semantic_frame(frame, point)
            assert not node._fuse_projected_semantic_frame(frame, point)
            assert not node._fuse_projected_semantic_frame(
                fusion_frame(stamp - 1, stamp - 1, point), point)
        assert node.fused_frame_count == 3
        assert len(node.pub_entropy_data.messages) == 1
        assert len(node.pub_semantic.messages) == len(node.pub_uncertainty.messages) == 1
        assert node.pub_semantic.messages[0].header.stamp == TimeMsg(
            sec=10, nanosec=400_000_000)
    finally:
        handle.unregister()


def test_same_source_new_coverage_advances_the_published_observation_time():
    node, source, handle = make_clocked_fusion_node()
    points = np.array([[0.01, 0.01, 0.01], [0.21, 0.01, 0.01]])
    try:
        node._fuse_projected_semantic_frame(
            fusion_frame(10_000_000_000, 10_000_000_000, points[:1]), points[:1])
        assert node._fuse_projected_semantic_frame(
            fusion_frame(10_040_000_000, 10_000_000_000, points), points)

        assert len(node.pub_entropy_data.messages) == 2
        assert node.pub_entropy_data.messages[-1].header.stamp == TimeMsg(
            sec=10, nanosec=40_000_000)
        assert node.latest_fused_observation_ns == 10_040_000_000
        assert node.voxel_map.voxels[(0, 0, 0)]['observation_count'] == 1
        assert node.voxel_map.voxels[(2, 0, 0)]['observation_count'] == 1
    finally:
        handle.unregister()


def test_stale_query_feature_is_not_interpreted_as_latest_text():
    node = object.__new__(GABsvmNode)
    node.feat_dim = 2
    node.last_query_text = 'blue car'
    node.last_query_class_idx = 1
    node.last_query_color = 'blue'
    node.vocab = ['road', 'car', 'unknown background']
    node.query_min_weight_sum = 1.0
    node.query_min_similarity = -1.0
    node.query_min_class_prob = 0.0
    node.query_require_class_argmax = False
    node.query_feature_weight = 0.7
    node.query_class_weight = 0.3
    node.query_allow_feature_fallback = False
    node.voxel_map = type(
        'Map',
        (),
        {
            'voxels': {
                (0, 0, 0): {
                    'feature_512': np.asarray([1.0, 0.0]),
                    'weight_sum': 2.0,
                    'pos': np.zeros(3),
                    'color_rgb': None,
                },
            },
            'get_evidence_probabilities': lambda self, key: np.asarray(
                [0.1, 0.8, 0.1]),
        },
    )()
    selections = []
    node.score_query_color = lambda voxel, color: None
    node.select_query_cluster = lambda candidates, **kwargs: selections.append(
        (candidates, kwargs))
    node.get_logger = lambda: type(
        'Logger', (), {'warn': lambda self, message: None})()
    message = Float32MultiArray()
    message.layout.dim = [MultiArrayDimension(
        label='query:red car', size=2, stride=2)]
    message.data = [1.0, 0.0]

    node.query_feature_cb(message)

    assert selections == []


def test_query_keeps_retrying_until_safe_goal_can_be_published():
    node = make_approach_node(np.zeros(3))
    node.semantic_backend = 'segformer'
    node.last_query_text = 'car'
    node.last_query_class_idx = 1
    node.last_query_color = None
    node.query_retry_pending = True
    node.projection_calibration_verified = True
    node.voxel_map.revision = 0
    node.query_retry_min_interval_sec = 0.0
    node.select_class_query_target = lambda class_idx, color: (
        {'pos': np.array([4.0, 0.0, 0.0])}, 1, 0, 0)
    published = []
    node._publish_query_goal = lambda *args, **kwargs: published.append(1) or True

    assert not node.query_class_cb(1, log_failure=False)
    assert node.query_retry_pending
    assert published == []
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0)
    node.voxel_map.revision = 1
    assert node.retry_pending_query()
    assert published == [1]
    assert not node.query_retry_pending


def test_pending_query_waits_for_changed_revision_and_retry_interval():
    node = object.__new__(GABsvmNode)
    node.semantic_backend = 'segformer'
    node.last_query_text = 'chair'
    node.last_query_class_idx = 1
    node.last_query_color = None
    node.query_retry_pending = True
    node.voxel_map = type('Map', (), {'revision': 4})()
    node.query_retry_min_interval_sec = 1.0
    node._last_query_retry_map_revision = 4
    node._last_query_retry_time_sec = 10.0
    now = [10.5]
    node.get_clock = lambda: type(
        'Clock',
        (),
        {'now': lambda self: type(
            'Now', (), {'nanoseconds': int(now[0] * 1e9)})()},
    )()
    calls = []
    node.query_class_cb = lambda *args, **kwargs: calls.append(True) or True

    assert not node.retry_pending_query()
    now[0] = 11.1
    assert not node.retry_pending_query()
    node.voxel_map.revision = 5
    assert node.retry_pending_query()
    assert calls == [True]


def test_clip_frame_products_must_share_exact_source_header():
    first = Header()
    first.stamp.sec = 10
    first.frame_id = 'camera'
    second = Header()
    second.stamp.sec = 11
    second.frame_id = 'camera'

    assert GABsvmNode._same_image_header(first, first)
    assert not GABsvmNode._same_image_header(first, second)


def test_approach_allows_candidate_at_obstacle_xy():
    node = make_approach_node(np.array([0.0, 0.0, 0.0]))
    node.voxel_map.add((1, 0, 0), [2.0, 0.0, 0.0], 0)
    node.voxel_map.add((1, 0, 1), [2.0, 0.0, 0.5], 1)
    key, position = node.find_approach_goal(np.array([4.0, 0.0, 0.0]), 1)
    assert key == (1, 0, 0)
    assert 'candidate_clearance_rejected' not in node._last_approach_diagnostics


def test_approach_snapshot_excludes_far_voxels_before_semantic_work():
    node = make_approach_node(np.zeros(3))
    node.voxel_map.add((20, 0, 0), [2.0, 0.0, 0.0], 0)
    node.voxel_map.add((60, 0, 0), [6.0, 0.0, 0.0], 0)
    node.voxel_map.add((900, 0, 0), [90.0, 0.0, 0.0], 0)
    calls = []
    original = node.voxel_map.get_probabilities

    def probabilities(key):
        calls.append(key)
        return original(key)

    node.voxel_map.get_probabilities = probabilities
    snapshot = node._build_query_approach_snapshot(
        (np.array([4.0, 0.0, 0.0]), np.array([8.0, 0.0, 0.0])))
    assert calls == [(20, 0, 0), (60, 0, 0)]
    assert len(snapshot.voxels) == 2
    node.voxel_map.voxels[(20, 0, 0)]['pos'][0] = 99.0
    assert snapshot.voxels[0].position[0] == 2.0
    assert not snapshot.voxels[0].position.flags.writeable


def test_query_source_hook_retries_image_time_tf_without_replaying_fusion():
    from semantic_mapping.runtime.query_source_index import QuerySourceIndex
    node, source, handle = make_clocked_fusion_node()
    node.base_frame = 'base_link'
    node.query_source_index = QuerySourceIndex(2)
    node.pending_query_sources = deque(maxlen=2)
    calls = []
    ready = [False]

    def historical_pose(target, frame, stamp):
        calls.append((target, frame, stamp.nanoseconds))
        if not ready[0]:
            raise RuntimeError('future TF has not arrived')
        result = np.eye(4)
        result[0, 3] = stamp.nanoseconds / 1e9
        return result

    node._points_transform_matrix = historical_pose
    point = np.array([[.01, .01, .01]])
    try:
        node.voxel_map.update(point, [1.], [6., 0.], timestamp_sec=10.,
                              source_id=('camera', 9_950_000_000))
        alpha = node.voxel_map.voxels[(0, 0, 0)]['alpha'].copy()
        node._update_query_source_index(('camera', 9_950_000_000), 10_000_000_000)
        assert not node.query_source_index.sources
        assert len(node.pending_query_sources) == 1
        ready[0] = True
        node.voxel_map.last_effective_updates = {}
        node._update_query_source_index(('camera', 10_050_000_000), 10_100_000_000)
        view = node.query_source_index.supporting_views([(0, 0, 0)], 0)[0]
        assert view['base_pose'][0][3] == 9.95
        assert view['image_ns'] == 9_950_000_000
        assert view['observation_ns'] == 10_000_000_000
        assert all(ns == 9_950_000_000 for _, _, ns in calls)
        np.testing.assert_array_equal(alpha, node.voxel_map.voxels[(0, 0, 0)]['alpha'])
        assert not node.pending_query_sources
    finally:
        handle.unregister()

#!/usr/bin/env python3
import importlib
import time
from dataclasses import fields

import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import (
    CameraInfo,
    Image,
    Imu,
    PointCloud2,
    PointField,
)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Float32MultiArray, Header, String
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as R
import numpy as np
import message_filters
import struct
from collections import deque
from cv_bridge import CvBridge
import sensor_msgs_py.point_cloud2 as pc2

# [仿真/Livox专用] 如果没装livox包这里可能会报错，可以注释掉下面这行
from livox_ros_driver2.msg import CustomMsg

from semantic_mapping.runtime.semantic_schema import (
    color_membership_score,
    parse_semantic_query,
)
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.semantic_profile_ros import (
    load_semantic_contract,
    read_semantic_capability,
    semantic_capability_qos,
)
from semantic_mapping.runtime.semantic_posterior import (
    float32_image_to_array,
    posterior_image_to_array,
    posterior_probabilities_to_logits,
    sample_posterior_bilinear,
)
from semantic_mapping.runtime.reliability_factors import (
    combine_reliability,
    compute_density_reliability,
    compute_local_point_density,
    compute_motion_reliability as compute_motion_reliability_factors,
    compute_normalized_view_radius,
    compute_range_reliability,
    compute_semantic_reliability,
    compute_view_reliability,
)
from semantic_mapping.runtime.semantic_projection import (
    project_points_pinhole,
    scale_camera_matrix as _scale_camera_matrix,
)
from semantic_mapping.runtime.voxel_map import VoxelMap
from semantic_mapping.runtime.query_source_index import QuerySourceIndex
from semantic_mapping.runtime.query_target import (
    ApproachPolicy,
    QueryClusterPolicy,
    rank_query_clusters,
    QueryApproachSnapshot,
    QueryApproachVoxel,
    QueryTargetSnapshot,
    plan_query_target,
    select_approach_goal,
)
# ⚠️ 终于加进来的 QoS 协议包！
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy


def _load_rcl_error(import_module=importlib.import_module):
    """Resolve the private RCLError location across ROS 2 releases."""
    try:
        rclpy_impl = import_module('rclpy._rclpy_pybind11')
    except ModuleNotFoundError:
        rclpy_impl = import_module('rclpy._rclpy')
    return rclpy_impl.RCLError


RCLError = _load_rcl_error()


DYNAMIC_SEMANTIC_CLASS_NAMES = (
    'person',
    'car',
    'truck',
    'bus',
    'bicycle',
    'electric_bicycle',
    'motorcycle',
)

# Kept as a public compatibility name for existing users and tests while the
# implementation lives in the ROS-independent projection module.
scale_camera_matrix = _scale_camera_matrix


def query_goal_yaw(object_pos, goal_pos, robot_position=None, face_target=True):
    """
    Choose a goal heading that does not force an avoidable final turn.

    Real-robot profiles keep the historical target-facing heading.  A
    simulation profile can instead align the heading with the approach path;
    this is the heading the base is already following and avoids asking the
    quadruped to rotate in place solely to look at the object.
    """
    object_xy = np.asarray(object_pos, dtype=float)[:2]
    goal_xy = np.asarray(goal_pos, dtype=float)[:2]
    if face_target or robot_position is None:
        direction = object_xy - goal_xy
    else:
        robot_xy = np.asarray(robot_position, dtype=float)[:2]
        direction = goal_xy - robot_xy
    if not np.isfinite(direction).all() or float(np.linalg.norm(direction)) <= 1e-9:
        return 0.0
    return float(np.arctan2(direction[1], direction[0]))


def segmentation_to_logits(
    class_ids,
    confidences,
    num_classes,
    unknown_probability_floor=0.5,
):
    """Convert a hard segmentation mask and confidence into class logits."""
    class_ids = np.asarray(class_ids, dtype=np.int64)
    confidences = np.asarray(confidences, dtype=np.float32)
    if class_ids.shape != confidences.shape:
        raise ValueError('class_ids and confidences must have the same shape')
    if num_classes <= 0:
        raise ValueError('num_classes must be positive')
    if num_classes == 1:
        return np.zeros(class_ids.shape + (1,), dtype=np.float32)

    unknown_index = num_classes - 1
    valid_ids = (class_ids >= 0) & (class_ids < num_classes)
    safe_ids = np.where(valid_ids, class_ids, unknown_index)
    confidence = np.nan_to_num(
        confidences, nan=0.0, posinf=1.0, neginf=0.0)
    confidence = np.clip(confidence, 0.0, 1.0)

    minimum_target = 1.0 / num_classes + 1e-6
    known_target = np.maximum(confidence, minimum_target)
    unknown_floor = float(np.clip(
        unknown_probability_floor, minimum_target, 1.0))
    unknown_target = np.maximum.reduce([
        confidence,
        1.0 - confidence,
        np.full_like(confidence, unknown_floor),
    ])
    target_probability = np.where(
        safe_ids == unknown_index, unknown_target, known_target)
    target_probability = np.clip(target_probability, minimum_target, 1.0 - 1e-6)

    other_probability = (1.0 - target_probability) / (num_classes - 1)
    probabilities = np.repeat(
        other_probability[..., np.newaxis], num_classes, axis=-1)
    np.put_along_axis(
        probabilities,
        safe_ids[..., np.newaxis],
        target_probability[..., np.newaxis],
        axis=-1,
    )
    return np.log(np.clip(probabilities, 1e-6, 1.0)).astype(np.float32)


def normalize_frame_id(frame_id):
    """Return a tf2-compatible frame id without a leading slash."""
    return str(frame_id or '').strip().lstrip('/')


def resolve_pointcloud_frame(configured_frame, message_frame, fallback_frame):
    """Resolve the coordinate frame in which point coordinates are expressed."""
    return (
        normalize_frame_id(configured_frame)
        or normalize_frame_id(message_frame)
        or normalize_frame_id(fallback_frame)
    )


class GABsvmNode(Node):
    def __init__(self):
        super().__init__('ga_bsvm_node')
        self.bridge = CvBridge()
        self.declare_parameter('ontology_profile', 'outdoor13')
        self.profile = open_profile(self.get_parameter('ontology_profile').value)
        self.semantic_capability = None
        self._accepted_semantic_capability = None
        self.declare_parameter(
            'semantic_capability_topic', '/segformer/semantic_capability')

        self.declare_parameter('pointcloud_topic', '/velodyne_points')
        self.declare_parameter('pointcloud_type', 'pointcloud2')
        self.declare_parameter('pointcloud_frame', '')
        self.declare_parameter('tf_buffer_cache_sec', 30.0)
        self.declare_parameter('tf_lookup_timeout_sec', 0.2)
        self.declare_parameter('tf_retry_queue_size', 5)
        self.declare_parameter('tf_retry_period_sec', 0.05)
        self.declare_parameter('tf_retry_max_age_sec', 2.5)
        self.declare_parameter('image_topic', '/camera/color/image_raw/compressed')
        self.declare_parameter('image_is_compressed', True)
        self.declare_parameter('image_encoding', 'rgb8')
        self.declare_parameter('camera_info_topic', '')
        self.declare_parameter('use_camera_info', False)
        self.declare_parameter('require_camera_info', False)
        self.declare_parameter('require_zero_distortion', False)
        self.declare_parameter('projection_calibration_verified', False)
        self.declare_parameter('imu_topic', '/handsfree/imu')
        self.declare_parameter('semantic_backend', 'clip')
        self.declare_parameter('clip_frame_topic', '/clip/frame')
        self.declare_parameter('clip_source_image_topic', '/clip/source_image')
        self.declare_parameter(
            'segformer_class_mask_topic', '/segformer/class_mask')
        self.declare_parameter(
            'segformer_confidence_topic', '/segformer/confidence')
        self.declare_parameter('segformer_use_full_posterior', True)
        self.declare_parameter(
            'segformer_project_posterior_topic',
            '/segformer/project_posterior')
        self.declare_parameter(
            'segformer_source_image_topic', '/segformer/source_image')
        self.declare_parameter('segformer_unknown_probability_floor', 0.5)
        self.declare_parameter('text_query_topic', '/text_query')
        self.declare_parameter('query_feature_topic', '/query_feature')
        self.declare_parameter('semantic_cloud_topic', '/semantic_cloud')
        self.declare_parameter('uncertainty_cloud_topic', '/uncertainty_cloud')
        self.declare_parameter('entropy_topic', '/voxel_entropy_data')
        self.declare_parameter('goal_pose_topic', '/goal_pose')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('legacy_map_publish_enabled', False)
        self.declare_parameter('semantic_cost_map_topic', '/semantic_cost_map')
        self.declare_parameter('query_target_pose_topic', '/query_target_pose')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('grid_rows', 3)
        self.declare_parameter('grid_cols', 4)
        self.declare_parameter('num_classes', self.profile.K)
        self.declare_parameter('feat_dim', 512)
        self.declare_parameter('vocab', list(self.profile.classes))
        self.declare_parameter('voxel_size', 0.1)
        self.declare_parameter('evidence_prior', 1.0)
        self.declare_parameter('evidence_strength', 1.0)
        self.declare_parameter('evidence_decay', 0.995)
        self.declare_parameter('evidence_decay_reference_sec', 0.1)
        self.declare_parameter('fusion_trace_dir', '')
        from semantic_mapping.runtime.target_confirmation import ConfirmationPolicy
        self.declare_parameter('confirmation_policy', 'none')
        self.declare_parameter('confirmation_motion_topic', '')
        for item in fields(ConfirmationPolicy):
            if item.name != 'mode':
                self.declare_parameter('confirmation_' + item.name, item.default)
        self.declare_parameter('max_frame_evidence', 3.0)
        self.declare_parameter('source_history_size', 32)
        self.declare_parameter('max_total_evidence', 200.0)
        # <= 0 derives the auxiliary EMA cap from max_total_evidence.
        self.declare_parameter('max_observation_weight', 0.0)
        self.declare_parameter('uncertainty_entropy_weight', 0.7)
        self.declare_parameter('dynamic_voxel_ttl_sec', 10.0)
        self.declare_parameter('voxel_ttl_sec', 300.0)
        self.declare_parameter('voxel_prune_period_sec', 2.0)
        self.declare_parameter('voxel_prune_radius_m', 30.0)
        self.declare_parameter('voxel_max_count', 250000)
        self.declare_parameter('semantic_costs', list(self.profile.semantic_costs))
        self.declare_parameter('query_min_weight_sum', 2.0)
        self.declare_parameter('query_min_class_prob', 0.25)
        self.declare_parameter('query_require_class_argmax', True)
        self.declare_parameter('query_min_similarity', 0.18)
        self.declare_parameter('query_feature_weight', 0.7)
        self.declare_parameter('query_class_weight', 0.3)
        self.declare_parameter('query_color_weight', 0.35)
        self.declare_parameter('query_min_color_score', 0.2)
        self.declare_parameter('query_min_color_support_ratio', 0.3)
        self.declare_parameter('query_allow_feature_fallback', True)
        self.declare_parameter('query_approach_radius_m', 1.5)
        self.declare_parameter('query_approach_distance_m', 1.0)
        self.declare_parameter('query_approach_min_distance_m', 0.6)
        self.declare_parameter('query_approach_min_confidence', 0.15)
        self.declare_parameter('query_approach_robot_height_m', 0.0)
        self.declare_parameter('query_approach_ground_tolerance_m', 0.1)
        self.declare_parameter('query_require_safe_approach', True)
        self.declare_parameter('query_prefer_robot_side', True)
        self.declare_parameter('query_require_robot_side', False)
        self.declare_parameter('query_face_target', True)
        self.declare_parameter('query_same_side_min_cosine', 0.0)
        self.declare_parameter('query_robot_distance_weight', 0.1)
        self.declare_parameter(
            'query_require_robot_pose_for_approach', False)
        self.declare_parameter('query_cluster_radius_m', 0.45)
        self.declare_parameter('query_cluster_min_voxels', 3)
        self.declare_parameter('query_cluster_min_evidence', 3.0)
        self.declare_parameter('query_cluster_support_weight', 0.08)
        self.declare_parameter('query_distance_weight', 0.01)
        self.declare_parameter('query_max_candidates', 5000)
        self.declare_parameter('query_fallback_max_attempts', 2)
        self.declare_parameter('query_retry_min_interval_sec', 1.0)
        self.declare_parameter(
            'query_class_max_extent_m', list(self.profile.query_max_extents))
        self.declare_parameter('cost_map_size_m', 50.0)
        self.declare_parameter('costmap_min_confidence', 0.15)
        self.declare_parameter('costmap_robot_clearance_m', 0.4)
        self.declare_parameter('costmap_min_height_m', -0.6)
        self.declare_parameter('costmap_max_height_m', 1.0)
        self.declare_parameter('sync_queue_size', 10)
        self.declare_parameter('sync_slop', 0.2)
        self.declare_parameter('process_every_n_frames', 5)
        self.declare_parameter('segformer_process_every_n_frames', 1)
        self.declare_parameter('entropy_publish_every_n_processed', 2)
        self.declare_parameter('cloud_publish_every_n_processed', 10)
        self.declare_parameter(
            'segformer_cloud_publish_every_n_processed', 1)
        self.declare_parameter('imu_window_sec', 0.15)
        self.declare_parameter('motion_angular_scale', 2.0)
        self.declare_parameter('motion_accel_scale', 3.0)
        self.declare_parameter('motion_min_reliability', 0.2)
        self.declare_parameter('motion_missing_reliability', 0.2)
        self.declare_parameter('imu_acceleration_scale', 1.0)
        self.declare_parameter('imu_gravity', 9.81)
        self.declare_parameter('density_scale', 8.0)
        self.declare_parameter('range_scale_m', 20.0)
        self.declare_parameter('view_edge_penalty', 0.4)
        self.declare_parameter('semantic_confidence_floor', 0.15)
        self.declare_parameter('camera_k', [
            554.25, 0.0, 320.5,
            0.0, 554.25, 240.5,
            0.0, 0.0, 1.0,
        ])
        self.declare_parameter('lidar_to_camera_translation', [0.2, 0.0, -0.03])
        self.declare_parameter('lidar_to_camera_quaternion', [-0.5, 0.5, -0.5, 0.5])

        self.pointcloud_topic = self.get_parameter('pointcloud_topic').value
        self.pointcloud_type = self.get_parameter('pointcloud_type').value
        self.pointcloud_frame = normalize_frame_id(
            self.get_parameter('pointcloud_frame').value)
        self.tf_buffer_cache_sec = max(
            1.0, float(self.get_parameter('tf_buffer_cache_sec').value))
        self.tf_lookup_timeout_sec = max(
            0.0, float(self.get_parameter('tf_lookup_timeout_sec').value))
        self.tf_retry_queue_size = max(
            0, int(self.get_parameter('tf_retry_queue_size').value))
        self.tf_retry_period_sec = max(
            0.01, float(self.get_parameter('tf_retry_period_sec').value))
        self.tf_retry_max_age_sec = max(
            0.1, float(self.get_parameter('tf_retry_max_age_sec').value))
        self.image_topic = self.get_parameter('image_topic').value
        self.image_is_compressed = bool(self.get_parameter('image_is_compressed').value)
        self.image_encoding = self.get_parameter('image_encoding').value
        self.camera_info_topic = str(
            self.get_parameter('camera_info_topic').value).strip()
        self.use_camera_info = bool(
            self.get_parameter('use_camera_info').value)
        self.require_camera_info = bool(
            self.get_parameter('require_camera_info').value)
        self.require_zero_distortion = bool(
            self.get_parameter('require_zero_distortion').value)
        self.projection_calibration_verified = bool(
            self.get_parameter('projection_calibration_verified').value)
        if self.require_camera_info and not self.use_camera_info:
            raise ValueError(
                'require_camera_info=true requires use_camera_info=true')
        if self.use_camera_info and not self.camera_info_topic:
            raise ValueError(
                'camera_info_topic must be set when use_camera_info=true')
        self.imu_topic = self.get_parameter('imu_topic').value
        self.semantic_backend = str(
            self.get_parameter('semantic_backend').value).strip().lower()
        if self.semantic_backend not in ('clip', 'segformer'):
            raise ValueError(
                'semantic_backend must be either "clip" or "segformer"')
        self.clip_frame_topic = self.get_parameter('clip_frame_topic').value
        self.clip_source_image_topic = self.get_parameter(
            'clip_source_image_topic').value
        self.segformer_class_mask_topic = self.get_parameter(
            'segformer_class_mask_topic').value
        self.segformer_confidence_topic = self.get_parameter(
            'segformer_confidence_topic').value
        self.segformer_use_full_posterior = bool(
            self.get_parameter('segformer_use_full_posterior').value)
        self.segformer_project_posterior_topic = self.get_parameter(
            'segformer_project_posterior_topic').value
        self.segformer_source_image_topic = self.get_parameter(
            'segformer_source_image_topic').value
        self.segformer_unknown_probability_floor = float(np.clip(
            self.get_parameter('segformer_unknown_probability_floor').value,
            0.0,
            1.0,
        ))
        self.text_query_topic = self.get_parameter('text_query_topic').value
        self.query_feature_topic = self.get_parameter('query_feature_topic').value
        self.semantic_cloud_topic = self.get_parameter('semantic_cloud_topic').value
        self.uncertainty_cloud_topic = self.get_parameter('uncertainty_cloud_topic').value
        self.entropy_topic = self.get_parameter('entropy_topic').value
        self.goal_pose_topic = self.get_parameter('goal_pose_topic').value
        self.map_topic = self.get_parameter('map_topic').value
        self.legacy_map_publish_enabled = bool(
            self.get_parameter('legacy_map_publish_enabled').value)
        self.semantic_cost_map_topic = self.get_parameter('semantic_cost_map_topic').value
        self.query_target_pose_topic = self.get_parameter(
            'query_target_pose_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.grid_rows = int(self.get_parameter('grid_rows').value)
        self.grid_cols = int(self.get_parameter('grid_cols').value)
        self.num_classes = int(self.get_parameter('num_classes').value)
        self.feat_dim = int(self.get_parameter('feat_dim').value)
        self.vocab = list(self.get_parameter('vocab').value)
        contract = load_semantic_contract({
            'ontology_profile': self.profile.id,
            'num_classes': self.num_classes,
            'vocab': self.vocab,
            'semantic_costs': self.get_parameter('semantic_costs').value,
        })
        self.profile = contract.profile
        self.traversable_class_ids = self.profile.traversable_ids
        self.dynamic_class_ids = self.profile.dynamic_ids
        self.voxel_size = float(self.get_parameter('voxel_size').value)
        self.evidence_prior = float(self.get_parameter('evidence_prior').value)
        self.evidence_strength = float(self.get_parameter('evidence_strength').value)
        self.evidence_decay = float(self.get_parameter('evidence_decay').value)
        self.evidence_decay_reference_sec = float(
            self.get_parameter('evidence_decay_reference_sec').value)
        self.max_frame_evidence = float(self.get_parameter('max_frame_evidence').value)
        self.source_history_size = int(self.get_parameter('source_history_size').value)
        self.max_total_evidence = float(self.get_parameter('max_total_evidence').value)
        configured_observation_weight = float(
            self.get_parameter('max_observation_weight').value)
        self.max_observation_weight = (
            configured_observation_weight
            if configured_observation_weight > 0.0
            else None
        )
        self.uncertainty_entropy_weight = float(
            self.get_parameter('uncertainty_entropy_weight').value)
        self.dynamic_voxel_ttl_sec = max(
            0.0,
            float(self.get_parameter('dynamic_voxel_ttl_sec').value),
        )
        self.voxel_ttl_sec = max(
            0.0,
            float(self.get_parameter('voxel_ttl_sec').value),
        )
        self.voxel_prune_period_sec = max(
            0.0,
            float(self.get_parameter('voxel_prune_period_sec').value),
        )
        self.voxel_prune_radius_m = max(
            0.0,
            float(self.get_parameter('voxel_prune_radius_m').value),
        )
        self.voxel_max_count = max(
            0,
            int(self.get_parameter('voxel_max_count').value),
        )
        self.query_min_weight_sum = float(self.get_parameter('query_min_weight_sum').value)
        self.query_min_class_prob = float(self.get_parameter('query_min_class_prob').value)
        self.query_require_class_argmax = bool(
            self.get_parameter('query_require_class_argmax').value)
        self.query_min_similarity = float(self.get_parameter('query_min_similarity').value)
        self.query_feature_weight = float(self.get_parameter('query_feature_weight').value)
        self.query_class_weight = float(self.get_parameter('query_class_weight').value)
        self.query_color_weight = float(np.clip(
            self.get_parameter('query_color_weight').value, 0.0, 1.0))
        self.query_min_color_score = float(np.clip(
            self.get_parameter('query_min_color_score').value, 0.0, 1.0))
        self.query_min_color_support_ratio = float(np.clip(
            self.get_parameter('query_min_color_support_ratio').value,
            0.0,
            1.0,
        ))
        self.query_allow_feature_fallback = bool(
            self.get_parameter('query_allow_feature_fallback').value)
        self.query_approach_radius_m = float(
            self.get_parameter('query_approach_radius_m').value)
        self.query_approach_distance_m = float(
            self.get_parameter('query_approach_distance_m').value)
        self.query_approach_min_distance_m = float(
            self.get_parameter('query_approach_min_distance_m').value)
        self.query_approach_min_confidence = float(np.clip(
            self.get_parameter('query_approach_min_confidence').value,
            0.0,
            1.0,
        ))
        self.query_approach_robot_height_m = float(
            self.get_parameter('query_approach_robot_height_m').value)
        self.query_approach_ground_tolerance_m = float(
            self.get_parameter('query_approach_ground_tolerance_m').value)
        self.query_require_safe_approach = bool(
            self.get_parameter('query_require_safe_approach').value)
        self.query_prefer_robot_side = bool(
            self.get_parameter('query_prefer_robot_side').value)
        self.query_require_robot_side = bool(
            self.get_parameter('query_require_robot_side').value)
        self.query_face_target = bool(
            self.get_parameter('query_face_target').value)
        self.query_same_side_min_cosine = float(np.clip(
            self.get_parameter('query_same_side_min_cosine').value,
            -1.0,
            1.0,
        ))
        self.query_robot_distance_weight = max(
            0.0,
            float(self.get_parameter('query_robot_distance_weight').value),
        )
        self.query_require_robot_pose_for_approach = bool(
            self.get_parameter(
                'query_require_robot_pose_for_approach').value)
        self.query_cluster_radius_m = float(
            self.get_parameter('query_cluster_radius_m').value)
        self.query_cluster_min_voxels = int(
            self.get_parameter('query_cluster_min_voxels').value)
        self.query_cluster_min_evidence = float(
            self.get_parameter('query_cluster_min_evidence').value)
        self.query_cluster_support_weight = float(
            self.get_parameter('query_cluster_support_weight').value)
        self.query_distance_weight = float(
            self.get_parameter('query_distance_weight').value)
        self.query_max_candidates = int(self.get_parameter('query_max_candidates').value)
        self.query_fallback_max_attempts = max(
            1,
            int(self.get_parameter('query_fallback_max_attempts').value),
        )
        self.query_retry_min_interval_sec = max(
            0.0,
            float(self.get_parameter('query_retry_min_interval_sec').value),
        )
        self.query_class_max_extent_m = list(
            self.get_parameter('query_class_max_extent_m').value)
        if len(self.query_class_max_extent_m) != self.num_classes:
            raise ValueError(
                'query_class_max_extent_m length must match num_classes')
        self.cost_map_size_m = float(self.get_parameter('cost_map_size_m').value)
        self.costmap_min_confidence = float(
            self.get_parameter('costmap_min_confidence').value)
        self.costmap_robot_clearance_m = float(
            self.get_parameter('costmap_robot_clearance_m').value)
        self.costmap_min_height_m = float(
            self.get_parameter('costmap_min_height_m').value)
        self.costmap_max_height_m = float(
            self.get_parameter('costmap_max_height_m').value)
        if self.costmap_min_height_m > self.costmap_max_height_m:
            raise ValueError(
                'costmap_min_height_m must not exceed costmap_max_height_m')
        self.sync_queue_size = int(self.get_parameter('sync_queue_size').value)
        self.sync_slop = float(self.get_parameter('sync_slop').value)
        self.imu_window_sec = float(self.get_parameter('imu_window_sec').value)
        self.motion_angular_scale = float(self.get_parameter('motion_angular_scale').value)
        self.motion_accel_scale = float(self.get_parameter('motion_accel_scale').value)
        self.motion_min_reliability = float(
            self.get_parameter('motion_min_reliability').value)
        self.motion_missing_reliability = float(np.clip(
            self.get_parameter('motion_missing_reliability').value,
            0.0,
            1.0,
        ))
        self.imu_acceleration_scale = float(
            self.get_parameter('imu_acceleration_scale').value)
        if (
            not np.isfinite(self.imu_acceleration_scale)
            or self.imu_acceleration_scale <= 0.0
        ):
            raise ValueError('imu_acceleration_scale must be finite and positive')
        self.imu_gravity = float(self.get_parameter('imu_gravity').value)
        self.density_scale = float(self.get_parameter('density_scale').value)
        self.range_scale_m = float(self.get_parameter('range_scale_m').value)
        self.view_edge_penalty = float(self.get_parameter('view_edge_penalty').value)
        self.semantic_confidence_floor = float(
            self.get_parameter('semantic_confidence_floor').value)
        self.process_every_n_frames = max(
            1,
            int(self.get_parameter('process_every_n_frames').value),
        )
        self.segformer_process_every_n_frames = max(
            1,
            int(self.get_parameter(
                'segformer_process_every_n_frames').value),
        )
        self.frame_stride = (
            self.segformer_process_every_n_frames
            if self.semantic_backend == 'segformer'
            else self.process_every_n_frames
        )
        self.entropy_publish_every_n_processed = max(
            1,
            int(self.get_parameter('entropy_publish_every_n_processed').value),
        )
        self.cloud_publish_every_n_processed = max(
            1,
            int(self.get_parameter('cloud_publish_every_n_processed').value),
        )
        self.segformer_cloud_publish_every_n_processed = max(
            1,
            int(self.get_parameter(
                'segformer_cloud_publish_every_n_processed').value),
        )
        self.cloud_publish_stride = (
            self.segformer_cloud_publish_every_n_processed
            if self.semantic_backend == 'segformer'
            else self.cloud_publish_every_n_processed
        )

        trans = self._float_list_param('lidar_to_camera_translation', 3)
        quat = self._float_list_param('lidar_to_camera_quaternion', 4)

        rot_matrix = R.from_quat(quat).as_matrix()
        self.T_lidar2cam = np.eye(4, dtype=np.float64)
        self.T_lidar2cam[:3, :3] = rot_matrix
        self.T_lidar2cam[:3, 3] = trans

        self.K = np.array(
            self._float_list_param('camera_k', 9),
            dtype=np.float64,
        ).reshape(3, 3)
        self.camera_info_width = 0
        self.camera_info_height = 0
        self.camera_info_received = False
        self.camera_info_wait_warned = False
        self.camera_distortion_warned = False

        # === 2. 传感器订阅与同步 ===
        self.imu_buffer = deque(maxlen=1000)
        self.imu_missing_warned = False
        self.imu_match_count = 0
        self.imu_miss_count = 0
        self.imu_sub = self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            qos_profile_sensor_data,
        )
        self.camera_info_sub = None
        if self.use_camera_info:
            self.camera_info_sub = self.create_subscription(
                CameraInfo,
                self.camera_info_topic,
                self.camera_info_callback,
                qos_profile_sensor_data,
            )

        self.clip_frame_sub = None
        self.clip_source_image_sub = None
        self.segformer_mask_sub = None
        self.segformer_confidence_sub = None
        self.segformer_posterior_sub = None
        self.segformer_source_image_sub = None

        if self.pointcloud_type == 'livox_custom':
            pointcloud_msg_type = CustomMsg
        elif self.pointcloud_type == 'pointcloud2':
            pointcloud_msg_type = PointCloud2
        else:
            self.get_logger().warn(
                f'未知 pointcloud_type={self.pointcloud_type}，回退到 pointcloud2。')
            self.pointcloud_type = 'pointcloud2'
            pointcloud_msg_type = PointCloud2

        self.pc_sub = message_filters.Subscriber(
            self,
            pointcloud_msg_type,
            self.pointcloud_topic,
            qos_profile=qos_profile_sensor_data,
        )
        if self.semantic_backend == 'clip':
            self.clip_frame_sub = message_filters.Subscriber(
                self,
                Image,
                self.clip_frame_topic,
                qos_profile=qos_profile_sensor_data,
            )
            self.clip_source_image_sub = message_filters.Subscriber(
                self,
                Image,
                self.clip_source_image_topic,
                qos_profile=qos_profile_sensor_data,
            )
            self.ts = message_filters.ApproximateTimeSynchronizer(
                [
                    self.pc_sub,
                    self.clip_frame_sub,
                    self.clip_source_image_sub,
                ],
                queue_size=self.sync_queue_size,
                slop=self.sync_slop,
            )
            self.ts.registerCallback(self.clip_sync_callback)
        else:
            self.segformer_source_image_sub = message_filters.Subscriber(
                self,
                Image,
                self.segformer_source_image_topic,
                qos_profile=qos_profile_sensor_data,
            )
            if self.segformer_use_full_posterior:
                self.segformer_posterior_sub = message_filters.Subscriber(
                    self,
                    Image,
                    self.segformer_project_posterior_topic,
                    qos_profile=qos_profile_sensor_data,
                )
                self.ts = message_filters.ApproximateTimeSynchronizer(
                    [
                        self.pc_sub,
                        self.segformer_posterior_sub,
                        self.segformer_source_image_sub,
                    ],
                    queue_size=self.sync_queue_size,
                    slop=self.sync_slop,
                )
                self.ts.registerCallback(
                    self.segformer_posterior_sync_callback)
            else:
                self.segformer_mask_sub = message_filters.Subscriber(
                    self,
                    Image,
                    self.segformer_class_mask_topic,
                    qos_profile=qos_profile_sensor_data,
                )
                self.segformer_confidence_sub = message_filters.Subscriber(
                    self,
                    Image,
                    self.segformer_confidence_topic,
                    qos_profile=qos_profile_sensor_data,
                )
                self.ts = message_filters.ApproximateTimeSynchronizer(
                    [
                        self.pc_sub,
                        self.segformer_mask_sub,
                        self.segformer_confidence_sub,
                        self.segformer_source_image_sub,
                    ],
                    queue_size=self.sync_queue_size,
                    slop=self.sync_slop,
                )
                self.ts.registerCallback(self.segformer_sync_callback)

        self.voxel_map = VoxelMap(
            voxel_size=self.voxel_size,
            K=self.num_classes,
            evidence_prior=self.evidence_prior,
            evidence_strength=self.evidence_strength,
            evidence_decay=self.evidence_decay,
            evidence_decay_reference_sec=self.evidence_decay_reference_sec,
            max_frame_evidence=self.max_frame_evidence,
            source_history_size=self.source_history_size,
            max_total_evidence=self.max_total_evidence,
            max_observation_weight=self.max_observation_weight,
            uncertainty_entropy_weight=self.uncertainty_entropy_weight,
            class_colors=self.profile.colors,
        )
        self.get_logger().info(
            f'Dirichlet VoxelMap 已创建，网格精度: {self.voxel_size:.3f}m')

        self.fusion_trace = None
        self.query_source_index = QuerySourceIndex(self.source_history_size)
        self.pending_query_sources = deque(maxlen=self.source_history_size)
        trace_dir = self.get_parameter('fusion_trace_dir').value
        if trace_dir:
            from semantic_mapping.runtime.fusion_trace import FusionTraceWriter
            parameters = {name: parameter.value for name, parameter
                          in self.get_parameters_by_prefix('').items()}
            self.fusion_trace = FusionTraceWriter(trace_dir, parameters)

        self.pub_semantic = self.create_publisher(PointCloud2, self.semantic_cloud_topic, 1)
        self.pub_uncertainty = self.create_publisher(PointCloud2, self.uncertainty_cloud_topic, 1)
        # 高精度熵数据话题: x/y/z + intensity(float32 香农熵)，供 active_perception_node 直读
        self.pub_entropy_data = self.create_publisher(PointCloud2, self.entropy_topic, 10)
        self.text_query_sub = self.create_subscription(
            String,
            self.text_query_topic,
            self.text_query_cb,
            10,
        )
        self.query_sub = None
        if self.semantic_backend == 'clip':
            self.query_sub = self.create_subscription(
                Float32MultiArray,
                self.query_feature_topic,
                self.query_feature_cb,
                10,
            )
        self.goal_pub = self.create_publisher(PoseStamped, self.goal_pose_topic, 10)
        self.query_target_pub = self.create_publisher(
            PoseStamped, self.query_target_pose_topic, 10)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = None
        if self.legacy_map_publish_enabled:
            self.map_pub = self.create_publisher(
                OccupancyGrid,
                self.map_topic,
                map_qos,
            )

        self.semantic_cost_dict = {
            idx: int(cost) for idx, cost in enumerate(contract.semantic_costs)
        }

        # 固定尺寸 50m x 50m，避免 StaticLayer 频繁 resizeMap 拖死 Nav2
        self.cost_map_origin_x = -self.cost_map_size_m / 2.0
        self.cost_map_origin_y = -self.cost_map_size_m / 2.0
        self.semantic_cost_pub = self.create_publisher(
            OccupancyGrid,
            self.semantic_cost_map_topic,
            map_qos,
        )
        # 1Hz 独立定时器，与点云回调解耦，避免数据海啸
        self.create_timer(1.0, self.publish_semantic_costmap)
        if self.voxel_prune_period_sec > 0.0:
            self.create_timer(
                self.voxel_prune_period_sec,
                self.prune_voxel_map,
            )

        self.tf_buffer = Buffer(
            cache_time=Duration(seconds=self.tf_buffer_cache_sec))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pending_tf_frames = deque()
        self.tf_queue_drop_count = 0
        self.create_timer(
            self.tf_retry_period_sec,
            self.retry_pending_tf_frames,
        )
        self.consecutive_tf_drops = 0
        self.frame_count = 0
        self.fused_frame_count = 0

        self.current_goal_key = None  # 用于记住目标的网格位置
        self.costmap_tf_warned = False
        self._last_approach_was_safe = False
        self.last_query_text = ''
        self.last_query_class_idx = None
        self.last_query_color = None
        self.query_retry_pending = False
        self.last_query_feature = None
        self.received_query_feature_text = ''
        self.received_query_feature = None
        self._last_query_retry_map_revision = None
        self._last_query_retry_time_sec = None
        self.latest_observation_ns = None
        self.latest_fused_observation_ns = None
        from semantic_mapping.runtime.confirmation_ros import TargetConfirmationAdapter
        policy = ConfirmationPolicy(
            mode=self.get_parameter('confirmation_policy').value,
            **{item.name: self.get_parameter('confirmation_' + item.name).value
               for item in fields(ConfirmationPolicy) if item.name != 'mode'})
        if policy.mode != 'none' and self.semantic_backend != 'segformer':
            raise ValueError('Target confirmation requires the SegFormer categorical backend')
        self.confirmation_max_age_sec = policy.max_age_sec
        self.confirmation = TargetConfirmationAdapter(
            self, policy, self.get_parameter('confirmation_motion_topic').value)
        self._clock_jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(
                min_forward=None,
                min_backward=Duration(nanoseconds=-1),
                on_clock_change=False,
            ),
            post_callback=self._on_clock_jump,
        )
        self.get_logger().info(
            'GA-BSVM 中枢已启动: '
            f'backend={self.semantic_backend}, '
            f'pointcloud={self.pointcloud_topic} ({self.pointcloud_type}), '
            f'pointcloud_frame={self.pointcloud_frame or "<message header>"}, '
            f'image={self.image_topic} compressed={self.image_is_compressed}, '
            f'imu={self.imu_topic}, frames={self.odom_frame}->{self.base_frame}')
        if self.semantic_backend == 'segformer':
            self.semantic_capability_sub = self.create_subscription(
                String,
                self.get_parameter('semantic_capability_topic').value,
                self.semantic_capability_callback,
                semantic_capability_qos(),
            )
            if self.segformer_use_full_posterior:
                self.get_logger().info(
                    'SegFormer fusion input: full project posterior '
                    f'{self.segformer_project_posterior_topic} (FP16 grid)')
            else:
                self.get_logger().warn(
                    'SegFormer fusion input: legacy hard mask + maximum '
                    'confidence. This mode is retained only for regression '
                    'comparison and compatibility.')
        if not self.projection_calibration_verified:
            self.get_logger().warn(
                'LiDAR-相机投影标定尚未标记为已验证；允许生成调试语义图，'
                '但不会发布 /query_target_pose 或 /goal_pose。')

    def _on_clock_jump(self, time_jump):
        """Reset observation state only after the ROS clock actually rewinds."""
        # A full old-epoch queue would evict every lower-stamped new message.
        with self.ts.lock:
            for queue in self.ts.queues:
                queue.clear()
        self.imu_buffer.clear()
        self.voxel_map.reset_clock(self.get_clock().now().nanoseconds / 1e9)
        if getattr(self, 'query_source_index', None) is not None:
            self.query_source_index.clear()
            self.pending_query_sources.clear()
        self.pending_tf_frames.clear()
        self.tf_buffer.clear()
        self.latest_observation_ns = None
        self.latest_fused_observation_ns = None
        self._last_query_retry_map_revision = None
        self._last_query_retry_time_sec = None
        self.fused_frame_count = 0
        if getattr(self, 'confirmation', None) is not None:
            self.confirmation.clock_reset()

    def destroy_node(self):
        """Release the clock callback before destroying ROS subscriptions."""
        self._clock_jump_handle.unregister()
        if getattr(self, 'confirmation', None) is not None:
            self.confirmation.close()
        return super().destroy_node()

    def semantic_capability_callback(self, message):
        """Accept one checkpoint contract for this map's entire lifetime."""
        try:
            capability = read_semantic_capability(message, self.profile)
            if (
                self._accepted_semantic_capability is not None
                and capability != self._accepted_semantic_capability
            ):
                raise ValueError('checkpoint changed; restart the semantic run')
        except ValueError as exc:
            self.semantic_capability = None
            self.query_retry_pending = False
            self.last_query_feature = None
            self.pending_tf_frames.clear()
            self.get_logger().warn(f'SegFormer capability rejected: {exc}')
            return
        self.semantic_capability = capability
        self._accepted_semantic_capability = capability
        supported = [
            capability.profile.classes[index]
            for index in sorted(capability.profile.supported_ids)
        ]
        self.get_logger().info(
            f'SegFormer capability ready: profile={self.profile.id}, '
            f'checkpoint={capability.checkpoint_id}, supported={supported}')

    def _float_list_param(self, name, expected_len):
        values = list(self.get_parameter(name).value)
        if len(values) != expected_len:
            raise ValueError(f'参数 {name} 需要 {expected_len} 个数值，当前为 {len(values)} 个。')
        return [float(v) for v in values]

    def imu_callback(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns == 0:
            stamp_ns = self.get_clock().now().nanoseconds
        angular_values = np.asarray([
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        ], dtype=np.float64)
        acceleration_values = np.asarray([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ], dtype=np.float64)
        if (
            not np.all(np.isfinite(angular_values))
            or not np.all(np.isfinite(acceleration_values))
        ):
            return
        angular_norm = np.linalg.norm(angular_values)
        acceleration_norm = (
            self.imu_acceleration_scale * np.linalg.norm(acceleration_values))
        self.imu_buffer.append((stamp_ns, angular_norm, acceleration_norm))

    def camera_info_callback(self, msg):
        """Use the calibrated intrinsics published for the active image mode."""
        if int(msg.width) <= 0 or int(msg.height) <= 0 or len(msg.k) != 9:
            self.get_logger().warn('CameraInfo 尺寸或 K 矩阵无效，忽略该消息。')
            return
        matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if (
            not np.all(np.isfinite(matrix))
            or matrix[0, 0] <= 0.0
            or matrix[1, 1] <= 0.0
        ):
            self.get_logger().warn('CameraInfo K 矩阵包含无效焦距，忽略该消息。')
            return
        distortion = np.asarray(msg.d, dtype=np.float64)
        has_distortion = bool(
            distortion.size and np.any(np.abs(distortion) > 1e-6))
        if has_distortion and self.require_zero_distortion:
            if not self.camera_distortion_warned:
                self.get_logger().warn(
                    'CameraInfo 含非零畸变参数，但当前投影不校正畸变；'
                    '请改用已校正图像及匹配 CameraInfo。')
                self.camera_distortion_warned = True
            return
        first_message = not self.camera_info_received
        self.K = matrix
        self.camera_info_width = int(msg.width)
        self.camera_info_height = int(msg.height)
        self.camera_info_received = True
        if first_message:
            self.get_logger().info(
                '已加载 CameraInfo: '
                f'{self.camera_info_width}x{self.camera_info_height}, '
                f'fx={self.K[0, 0]:.3f}, fy={self.K[1, 1]:.3f}, '
                f'cx={self.K[0, 2]:.3f}, cy={self.K[1, 2]:.3f}')

    def compute_motion_reliability(self, stamp):
        """Estimate image/point reliability from time-aligned body motion."""
        if not self.imu_buffer:
            return self._missing_imu_motion_reliability('IMU buffer is empty')

        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp_ns == 0:
            stamp_ns = self.get_clock().now().nanoseconds
        window_ns = max(int(self.imu_window_sec * 1e9), 1)
        samples = [
            sample for sample in self.imu_buffer
            if abs(sample[0] - stamp_ns) <= window_ns
        ]
        if not samples:
            return self._missing_imu_motion_reliability(
                'no time-aligned IMU sample')

        self.imu_match_count += 1
        if self.imu_missing_warned:
            self.get_logger().info(
                'IMU 时间对齐已恢复，重新使用运动可靠度估计。')
            self.imu_missing_warned = False

        try:
            return compute_motion_reliability_factors(
                [sample[1] for sample in samples],
                [sample[2] for sample in samples],
                self.motion_angular_scale,
                self.motion_accel_scale,
                self.imu_gravity,
                self.motion_min_reliability,
            )
        except ValueError as exc:
            return self._missing_imu_motion_reliability(str(exc))

    def _missing_imu_motion_reliability(self, reason):
        """Return conservative reliability when motion evidence is missing."""
        self.imu_miss_count += 1
        if not self.imu_missing_warned:
            self.get_logger().warn(
                'IMU 运动可靠度失败关闭: '
                f'{reason}; reliability='
                f'{self.motion_missing_reliability:.3f}.')
            self.imu_missing_warned = True
        return self.motion_missing_reliability, 0.0, 0.0

    def parse_livox_msg(self, msg):
        if len(msg.points) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        points = np.array([[p.x, p.y, p.z] for p in msg.points], dtype=np.float32)
        valid = np.all(np.isfinite(points), axis=1) & (np.linalg.norm(points, axis=1) > 0.1)
        return points[valid]

    def parse_pointcloud2_msg(self, msg):
        points = []
        for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            points.append([p[0], p[1], p[2]])
        points = np.array(points, dtype=np.float32)
        if len(points) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        valid = np.all(np.isfinite(points), axis=1) & (np.linalg.norm(points, axis=1) > 0.1)
        return points[valid]

    def project_points(self, points_3d, H, W):
        return project_points_pinhole(
            points_3d,
            self.T_lidar2cam,
            self.K,
            H,
            W,
            self.camera_info_width,
            self.camera_info_height,
        )

    def text_query_cb(self, msg):
        self.last_query_text = msg.data.strip().lower()
        if not self.last_query_text:
            self.get_logger().warn('收到空查询，忽略。')
            return
        confirmation = getattr(self, 'confirmation', None)
        if confirmation is not None:
            confirmation.cancel('query_replaced')
        self.query_retry_pending = False
        self.last_query_feature = None
        self._last_query_retry_map_revision = None
        self._last_query_retry_time_sec = None
        if self.semantic_backend == 'segformer':
            profile = (
                self.semantic_capability.profile
                if self.semantic_capability is not None else self.profile
            )
            decision = profile.resolve_query(self.last_query_text)
            self.last_query_class_idx = decision.class_id
            self.last_query_color = decision.color
            if not decision.accepted:
                self.get_logger().warn(
                    f'SegFormer query rejected ({decision.status.value}): '
                    f'"{self.last_query_text}"')
                return
            self.query_retry_pending = True
            self.get_logger().info(
                f'SegFormer query accepted: class={decision.class_name}, '
                f'color={decision.color or "none"}')
            self.query_class_cb(decision.class_id, decision.color)
            return
        (
            self.last_query_class_idx,
            self.last_query_color,
        ) = parse_semantic_query(self.last_query_text, self.vocab)
        parsed_class = (
            self.vocab[self.last_query_class_idx]
            if self.last_query_class_idx is not None
            else 'unresolved'
        )
        self.get_logger().info(
            f'解析查询: query="{self.last_query_text}", '
            f'class={parsed_class}, color={self.last_query_color or "none"}')
        self.query_retry_pending = True
        self.last_query_feature = None
        if self.semantic_backend == 'clip':
            if (
                self.received_query_feature is not None
                and self.received_query_feature_text == self.last_query_text
            ):
                self.last_query_feature = self.received_query_feature.copy()
                self._try_clip_query(self.last_query_feature)
            return

    def get_query_class_index(self):
        if not self.last_query_text:
            return None
        query_class_idx, query_color = parse_semantic_query(
            self.last_query_text, self.vocab)
        self.last_query_class_idx = query_class_idx
        self.last_query_color = query_color
        return query_class_idx

    def _query_retry_time_sec(self):
        """Read the active ROS clock, with a test-only wall-clock fallback."""
        try:
            return self.get_clock().now().nanoseconds / 1e9
        except (AttributeError, TypeError, ValueError):
            return time.monotonic()

    def _query_map_revision(self):
        """Return the map revision when the active map exposes one."""
        voxel_map = getattr(self, 'voxel_map', None)
        revision = getattr(voxel_map, 'revision', None)
        if revision is None:
            return None
        try:
            return int(revision)
        except (TypeError, ValueError):
            return None

    def _record_query_attempt(self):
        """Remember the map state and time used by the latest query attempt."""
        self._last_query_retry_map_revision = self._query_map_revision()
        self._last_query_retry_time_sec = self._query_retry_time_sec()

    def _query_retry_allowed(self):
        """Gate retries on a changed map revision and a minimum interval."""
        last_time = getattr(self, '_last_query_retry_time_sec', None)
        if last_time is None:
            return True
        current_revision = self._query_map_revision()
        last_revision = getattr(self, '_last_query_retry_map_revision', None)
        if current_revision is not None and current_revision == last_revision:
            return False
        elapsed = self._query_retry_time_sec() - last_time
        return elapsed < 0.0 or elapsed >= getattr(
            self, 'query_retry_min_interval_sec', 1.0)

    def get_robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.odom_frame,
                self.base_frame,
                rclpy.time.Time(),
            )
            return np.array([
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            ], dtype=np.float32)
        except Exception:
            return None

    def prune_voxel_map(self):
        """Bound semantic-map lifetime and memory using the ROS clock."""
        now_sec = self.get_clock().now().nanoseconds / 1e9
        robot_position = self.get_robot_position()
        result = self.voxel_map.prune(
            now_sec,
            dynamic_class_ids=self.dynamic_class_ids,
            dynamic_ttl_sec=self.dynamic_voxel_ttl_sec,
            stale_ttl_sec=self.voxel_ttl_sec,
            center=robot_position,
            max_distance_m=self.voxel_prune_radius_m,
            max_count=self.voxel_max_count,
        )
        trace = getattr(self, 'fusion_trace', None)
        if trace is not None:
            trace.prune(now_sec, robot_position)
        if (
            self.current_goal_key is not None
            and self.current_goal_key not in self.voxel_map.voxels
        ):
            self.current_goal_key = None
        if result['total'] > 0:
            self.get_logger().info(
                '语义体素剪枝: '
                f'dynamic_ttl={result["dynamic_ttl"]}, '
                f'stale_ttl={result["stale_ttl"]}, '
                f'distance={result["distance"]}, '
                f'max_count={result["max_count"]}, '
                f'remaining={result["remaining"]}')
        return result

    def score_query_color(self, voxel, query_color):
        """Return a named-color score, or ``None`` when no color is requested."""
        if query_color is None:
            return None
        return color_membership_score(voxel.get('color_rgb'), query_color)

    def select_query_cluster(self, candidates, query_class_idx=None, query_color=None):
        """Adapt node parameters to the pure spatial-instance ranking policy."""
        if not candidates:
            self._last_query_clusters, self._last_cluster_selection_diagnostics = (
                rank_query_clusters((), None))
            return None
        policy = QueryClusterPolicy(
            query_max_candidates=self.query_max_candidates,
            query_cluster_radius_m=self.query_cluster_radius_m,
            query_cluster_min_voxels=self.query_cluster_min_voxels,
            query_cluster_min_evidence=self.query_cluster_min_evidence,
            query_class_max_extent_m=self.query_class_max_extent_m,
            query_cluster_support_weight=self.query_cluster_support_weight,
            query_distance_weight=self.query_distance_weight,
            query_min_color_score=getattr(self, 'query_min_color_score', 0.0),
            query_color_weight=getattr(self, 'query_color_weight', 0.35),
            query_min_color_support_ratio=getattr(self, 'query_min_color_support_ratio', 0.3),
        )
        stamp_ns = getattr(self, 'latest_observation_ns', None)
        map_time = None if stamp_ns is None else stamp_ns / 1e9
        mapping = getattr(self, 'voxel_map', None)
        if map_time is None and mapping is not None:
            stamps = [v.get('last_decay_at_sec') for v in self.voxel_map.voxels.values()]
            map_time = max((stamp for stamp in stamps if stamp is not None), default=None)
        ranked, diagnostics = rank_query_clusters(
            candidates, policy, self.get_robot_position(), query_class_idx, query_color,
            map_time_sec=map_time,
            recent_observation_sec=getattr(self, 'confirmation_max_age_sec', 60.0))
        if mapping is not None and query_class_idx is not None:
            updates = getattr(mapping, 'last_effective_updates', {})
            for candidate in ranked:
                contributions = [updates[key] for key in candidate['voxel_keys'] if key in updates]
                total = sum(value[0] for value in contributions)
                candidate['recent_class_support'] = (
                    sum(value[0] * value[1][query_class_idx] for value in contributions) / total
                    if total > 0 else None)
                target_mass = sum(value[0] * value[1][query_class_idx] for value in contributions)
                if target_mass > 0:
                    center = sum(updates[key][0] * updates[key][1][query_class_idx]
                                 * mapping.voxels[key]['pos'] for key in candidate['voxel_keys']
                                 if key in updates) / target_mass
                    candidate['position_shift_m'] = float(
                        np.linalg.norm(center - candidate['pos']))
        self._last_query_clusters = ranked
        source_index = getattr(self, 'query_source_index', None)
        if source_index is not None and mapping is not None and query_class_idx is not None:
            for candidate in ranked:
                candidate['supporting_views'] = source_index.supporting_views(
                    candidate['voxel_keys'], query_class_idx, mapping.voxels.keys())
        self._last_cluster_selection_diagnostics = diagnostics
        return ranked[0] if ranked else None

    def _build_query_approach_snapshot(self, object_positions=()):
        """Adapt the mutable voxel map into one read-only approach snapshot."""
        diagnostics = {
            'low_weight_rejected': 0,
            'non_traversable_rejected': 0,
            'low_confidence_rejected': 0,
            'ground_height_rejected': 0,
        }
        traversable_voxels = []
        robot_position = self.get_robot_position()
        robot_height = getattr(self, 'query_approach_robot_height_m', 0.0)
        ground_height = (
            float(robot_position[2]) - robot_height
            if robot_height > 0.0 and robot_position is not None else None)
        centers = tuple(np.asarray(pos)[:2] for pos in object_positions)
        traversable_class_ids = getattr(self, 'traversable_class_ids', ())
        for key, voxel in self.voxel_map.voxels.items():
            if centers and not any(
                self.query_approach_min_distance_m
                <= float(np.linalg.norm(voxel['pos'][:2] - center))
                <= self.query_approach_radius_m
                for center in centers
            ):
                continue
            if voxel['weight_sum'] < self.query_min_weight_sum:
                diagnostics['low_weight_rejected'] += 1
                continue
            probabilities = self.voxel_map.get_probabilities(key)
            class_index = int(np.argmax(probabilities))
            if class_index not in traversable_class_ids:
                diagnostics['non_traversable_rejected'] += 1
                continue
            # The flat indoor profile queries after restoring a level body.
            # Floor-labelled furniture points must not become approach goals.
            if ground_height is not None and abs(
                float(voxel['pos'][2]) - ground_height
            ) > self.query_approach_ground_tolerance_m:
                diagnostics['ground_height_rejected'] += 1
                continue
            confidence = self.voxel_map.get_confidence(key)
            if confidence < self.query_approach_min_confidence:
                diagnostics['low_confidence_rejected'] += 1
                continue
            traversable_voxels.append(QueryApproachVoxel(
                key=key,
                position=voxel['pos'],
                confidence=float(confidence),
            ))
        return QueryApproachSnapshot(
            voxels=tuple(traversable_voxels),
            robot_position=robot_position,
            voxel_size=self.voxel_map.voxel_size,
            total_voxels=len(self.voxel_map.voxels),
            filtered_diagnostics=diagnostics,
            map_revision=self._query_map_revision() or 0,
        )

    def _query_approach_policy(self):
        return ApproachPolicy(
            min_distance_m=self.query_approach_min_distance_m,
            max_distance_m=self.query_approach_radius_m,
            desired_distance_m=self.query_approach_distance_m,
            robot_distance_weight=getattr(
                self, 'query_robot_distance_weight', 0.1),
            prefer_robot_side=getattr(
                self, 'query_prefer_robot_side', True),
            require_robot_side=getattr(
                self, 'query_require_robot_side', False),
            same_side_min_cosine=getattr(
                self, 'query_same_side_min_cosine', 0.0),
            require_robot_pose=getattr(
                self, 'query_require_robot_pose_for_approach', False),
            require_safe=self.query_require_safe_approach,
        )

    def _record_approach_decision(self, decision):
        self._last_approach_was_safe = bool(decision.safe)
        self._last_approach_diagnostics = dict(decision.diagnostics)
        if decision.reason == 'robot_pose_missing':
            self.get_logger().warn(
                '无法获取机器人位姿，拒绝选择可能位于物体另一侧的接近点。')
        elif decision.reason == 'robot_pose_missing_for_fallback':
            self.get_logger().warn(
                '没有安全可通行接近点且机器人位姿不可用，拒绝回退到物体中心。')
        elif decision.succeeded and decision.safe:
            same_side = decision.diagnostics.get('same_side', True)
            self.get_logger().info(
                f'接近点: x={decision.position[0]:.2f}, '
                f'y={decision.position[1]:.2f}, 机器人同侧={same_side}')
        elif decision.fallback_used:
            self.get_logger().warn(
                '没有找到满足语义约束的可通行体素，使用视线方向接近点；'
                '该回退仅应用于仿真配置。')
        return decision.key, decision.position

    def find_approach_goal(
        self,
        object_pos,
        query_class_idx,
        approach_snapshot=None,
    ):
        """Find an approach goal using one shared map-derived snapshot."""
        is_traversable_query = (
            query_class_idx in getattr(self, 'traversable_class_ids', ())
        )
        if approach_snapshot is None and is_traversable_query:
            key = self.voxel_map.get_voxel_indices(object_pos)
            self._last_approach_was_safe = True
            self._last_approach_diagnostics = {
                'total_voxels': len(self.voxel_map.voxels),
                'selected': 1,
            }
            return key, object_pos
        if approach_snapshot is None:
            approach_snapshot = self._build_query_approach_snapshot((object_pos,))
        decision = select_approach_goal(
            approach_snapshot,
            object_pos,
            self._query_approach_policy(),
            is_traversable_query=is_traversable_query,
        )
        return self._record_approach_decision(decision)

    def _ranked_query_candidates(self, selected):
        """Return the ranked clusters from the latest query selection."""
        if selected is None:
            return []
        ranked = getattr(self, '_last_query_clusters', None)
        if not ranked or ranked[0] is not selected:
            return [selected]
        return ranked

    def _try_ranked_query_goals(self, selected, query_class_idx, query_source):
        """Publish the first ranked same-class target with a valid approach."""
        candidates = self._ranked_query_candidates(selected)
        if not candidates:
            return False
        if not getattr(self, 'projection_calibration_verified', False):
            # Calibration failure is global; do not scan the map or retry each
            # cluster just to repeat the same refusal.
            return self._publish_query_goal(
                candidates[0], query_class_idx, query_source=query_source)

        attempt_limit = getattr(self, 'query_fallback_max_attempts', 2)
        target_snapshot = QueryTargetSnapshot(
            candidates=tuple(candidates[:max(0, int(attempt_limit))]),
            map_revision=self._query_map_revision() or 0,
        )
        is_traversable = query_class_idx in getattr(
            self, 'traversable_class_ids', ())
        if is_traversable:
            approach_snapshot = QueryApproachSnapshot(
                voxels=(), robot_position=None,
                voxel_size=self.voxel_map.voxel_size,
                total_voxels=len(self.voxel_map.voxels),
                filtered_diagnostics={},
            )
        else:
            approach_snapshot = self._build_query_approach_snapshot(
                tuple(item['pos'] for item in target_snapshot.candidates))
        policy = self._query_approach_policy()

        def evaluate_candidate(candidate):
            return select_approach_goal(
                approach_snapshot, candidate['pos'], policy,
                is_traversable_query=is_traversable,
            )

        decision = plan_query_target(
            target_snapshot, attempt_limit, evaluate_candidate)
        if not decision.succeeded:
            if decision.approach is not None:
                self._record_approach_decision(decision.approach)
                self.get_logger().warn(
                    f'找到 query="{self.last_query_text}"，但候选均无可用接近点。'
                    f'diagnostics={dict(decision.approach.diagnostics)}')
            return False
        if decision.attempts > 1:
            self.get_logger().info(
                f'首选同类目标没有可用接近点，改用第 '
                f'{decision.attempts} 个候选目标。')
        return self._publish_query_goal(
            decision.candidate, query_class_idx, query_source,
            approach_decision=decision.approach,
        )

    def select_class_query_target(self, query_class_idx, query_color=None):
        """Select a target using categorical and optional color evidence."""
        candidates = []
        candidate_count = 0
        class_rejected_count = 0
        color_rejected_count = 0
        color_evaluated_count = 0
        max_color_score = 0.0
        best_color_rgb = None
        max_evidence_probability = 0.0
        max_posterior_probability = 0.0
        dominant_query_voxels = 0
        dominant_counts = np.zeros(self.voxel_map.K, dtype=np.int64)
        require_argmax = getattr(
            self, 'query_require_class_argmax', True)
        for key, voxel in self.voxel_map.voxels.items():
            if voxel['weight_sum'] < self.query_min_weight_sum:
                continue
            candidate_count += 1
            posterior_probabilities = self.voxel_map.get_probabilities(key)
            evidence_probabilities = (
                self.voxel_map.get_evidence_probabilities(key))
            dominant_class = int(np.argmax(evidence_probabilities))
            dominant_counts[dominant_class] += 1
            if dominant_class == query_class_idx:
                dominant_query_voxels += 1
            class_probability = float(
                evidence_probabilities[query_class_idx])
            posterior_probability = float(
                posterior_probabilities[query_class_idx])
            max_evidence_probability = max(
                max_evidence_probability, class_probability)
            max_posterior_probability = max(
                max_posterior_probability, posterior_probability)
            if (
                class_probability < self.query_min_class_prob
                or (require_argmax and dominant_class != query_class_idx)
            ):
                class_rejected_count += 1
                continue
            color_score = self.score_query_color(voxel, query_color)
            if color_score is not None:
                color_evaluated_count += 1
                if color_score > max_color_score:
                    max_color_score = float(color_score)
                    color_rgb = voxel.get('color_rgb')
                    best_color_rgb = (
                        None if color_rgb is None
                        else np.asarray(color_rgb, dtype=np.float32).copy()
                    )
            if (
                color_score is not None
                and color_score < self.query_min_color_score
            ):
                color_rejected_count += 1
            score = class_probability
            candidates.append({
                'key': key,
                'pos': voxel['pos'],
                'similarity': 0.0,
                'class_probability': class_probability,
                'posterior_probability': posterior_probability,
                'color_score': color_score or 0.0,
                'color_rgb': voxel.get('color_rgb'),
                'score': score,
                'evidence': voxel['weight_sum'],
                'last_effective_observed_at_sec': voxel.get('last_effective_observed_at_sec'),
                'uncertainty': self.voxel_map.get_uncertainty(key)[2],
            })
        selected = self.select_query_cluster(
            candidates,
            query_class_idx=query_class_idx,
            query_color=query_color,
        )
        self._last_class_query_diagnostics = {
            'max_evidence_probability': max_evidence_probability,
            'max_posterior_probability': max_posterior_probability,
            'dominant_query_voxels': dominant_query_voxels,
            'passed_class_gate': candidate_count - class_rejected_count,
            'dominant_counts': dominant_counts,
            'query_color': query_color,
            'color_evaluated_count': color_evaluated_count,
            'color_rejected_count': color_rejected_count,
            'max_color_score': max_color_score,
            'best_color_rgb': best_color_rgb,
        }
        return (
            selected,
            candidate_count,
            class_rejected_count,
            color_rejected_count,
        )

    def format_class_query_diagnostics(self):
        diagnostics = getattr(self, '_last_class_query_diagnostics', None)
        if diagnostics is None:
            return ''
        counts = diagnostics['dominant_counts']
        top_indices = np.argsort(counts)[::-1][:3]
        top_classes = ', '.join(
            f'{self.vocab[index]}:{int(counts[index])}'
            for index in top_indices
            if counts[index] > 0
        ) or 'none'
        query_color = diagnostics['query_color']
        if query_color is None:
            color_status = '颜色筛选=未请求'
        elif diagnostics['passed_class_gate'] == 0:
            color_status = '颜色筛选=未执行(类别门控无候选)'
        else:
            best_color_rgb = diagnostics['best_color_rgb']
            if best_color_rgb is not None and np.max(best_color_rgb) <= 1.0:
                best_color_rgb = best_color_rgb * 255.0
            rgb_text = (
                'none'
                if best_color_rgb is None
                else ','.join(
                    str(int(np.clip(round(value), 0, 255)))
                    for value in best_color_rgb
                )
            )
            color_status = (
                f'颜色已评估={diagnostics["color_evaluated_count"]}, '
                f'低颜色分数体素={diagnostics["color_rejected_count"]}, '
                f'最高颜色分数={diagnostics["max_color_score"]:.3f}, '
                f'最佳RGB=[{rgb_text}]'
            )
            cluster_diagnostics = getattr(
                self, '_last_cluster_selection_diagnostics', {})
            color_status += (
                f', 颜色拒绝簇='
                f'{cluster_diagnostics.get("color_rejected_clusters", 0)}, '
                f'最高簇颜色均值='
                f'{cluster_diagnostics.get("max_cluster_color_score", 0.0):.3f}, '
                f'最高簇颜色支持率='
                f'{cluster_diagnostics.get("max_cluster_color_support_ratio", 0.0):.1%}'
            )
        return (
            f'最高观测证据概率={diagnostics["max_evidence_probability"]:.3f}, '
            f'最高原始后验={diagnostics["max_posterior_probability"]:.3f}, '
            f'查询类为主类别体素={diagnostics["dominant_query_voxels"]}, '
            f'通过类别门控={diagnostics["passed_class_gate"]}, '
            f'{color_status}, '
            f'主类别Top3=[{top_classes}]'
        )

    def _publish_query_goal(
        self,
        selected,
        query_class_idx,
        query_source,
        approach_snapshot=None,
        approach_decision=None,
    ):
        if not getattr(self, 'projection_calibration_verified', False):
            self.get_logger().warn(
                f'找到 query="{self.last_query_text}"，但 LiDAR-相机投影标定'
                '尚未验证，拒绝发布目标位姿和导航目标。')
            return False
        object_pos = selected['pos']
        if approach_decision is None:
            goal_key, goal_pos = self.find_approach_goal(
                object_pos, query_class_idx,
                approach_snapshot=approach_snapshot,
            )
        else:
            goal_key, goal_pos = self._record_approach_decision(
                approach_decision)
        if goal_pos is None:
            diagnostics = getattr(self, '_last_approach_diagnostics', {})
            self.get_logger().warn(
                f'找到 query="{self.last_query_text}"，但附近没有满足可通行、间距和同侧要求的'
                f'traversable 接近点。diagnostics={diagnostics}')
            return False
        self.current_goal_key = (
            goal_key if self._last_approach_was_safe else None)

        self.get_logger().info(
            f'🎯 [导航触发] backend={query_source}, '
            f'query="{self.last_query_text}", score={selected["score"]:.3f}, '
            f'sim={selected["similarity"]:.3f}, '
            f'class_evidence_prob={selected["class_probability"]:.3f}, '
            f'color={self.last_query_color or "none"}, '
            f'color_score={selected.get("color_score", 0.0):.3f}, '
            f'color_support={selected.get("color_support_ratio", 0.0):.1%}, '
            f'cluster={selected["voxel_count"]} voxels, '
            f'evidence={selected["evidence"]:.1f}, '
            f'目标坐标: x={object_pos[0]:.2f}, y={object_pos[1]:.2f}, '
            f'导航坐标: x={goal_pos[0]:.2f}, y={goal_pos[1]:.2f}')

        target = PoseStamped()
        target.header.frame_id = self.odom_frame
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = float(object_pos[0])
        target.pose.position.y = float(object_pos[1])
        target.pose.position.z = float(object_pos[2])
        target.pose.orientation.w = 1.0
        self.query_target_pub.publish(target)
        confirmation = getattr(self, 'confirmation', None)
        if confirmation is not None:
            confirmation.note_publication(selected)

        goal = PoseStamped()
        goal.header.frame_id = self.odom_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(goal_pos[0])
        goal.pose.position.y = float(goal_pos[1])
        goal.pose.position.z = float(goal_pos[2])
        yaw = query_goal_yaw(
            object_pos,
            goal_pos,
            robot_position=self.get_robot_position(),
            face_target=getattr(self, 'query_face_target', True),
        )
        goal.pose.orientation.z = float(np.sin(yaw / 2.0))
        goal.pose.orientation.w = float(np.cos(yaw / 2.0))
        self.goal_pub.publish(goal)
        return True

    def query_class_cb(
        self,
        query_class_idx,
        query_color=None,
        log_failure=True,
    ):
        self._record_query_attempt()
        confirmation = getattr(self, 'confirmation', None)
        if (confirmation is not None and confirmation.policy.mode != 'none'
                and self.projection_calibration_verified):
            self.query_retry_pending = False
            confirmation.start(query_class_idx, query_color)
            return confirmation.session.status == 'executing'
        (
            selected,
            candidate_count,
            class_rejected_count,
            color_rejected_count,
        ) = self.select_class_query_target(query_class_idx, query_color)
        if selected is None:
            if log_failure:
                self.get_logger().warn(
                    f'🔍 未找到合适目标。backend=segformer, '
                    f'query="{self.last_query_text}", '
                    f'候选体素={candidate_count}, '
                    f'类别阈值过滤={class_rejected_count}, '
                    f'{self.format_class_query_diagnostics()}')
            return False
        published = self._try_ranked_query_goals(
            selected, query_class_idx, query_source='segformer')
        self.query_retry_pending = (
            not published
            and getattr(self, 'projection_calibration_verified', False)
        )
        return published

    def query_feature_cb(self, msg):
        query_feat = np.array(msg.data, dtype=np.float32)
        if query_feat.size != self.feat_dim:
            self.get_logger().warn(
                f'查询特征维度错误: {query_feat.size}, 期望 {self.feat_dim}')
            return
        query_norm = np.linalg.norm(query_feat)
        if query_norm <= 1e-6:
            self.get_logger().warn('查询特征范数为零，忽略本次查询。')
            return
        query_feat = query_feat / query_norm
        label = msg.layout.dim[0].label if msg.layout.dim else ''
        feature_query_text = (
            label[len('query:'):].strip().lower()
            if label.startswith('query:')
            else ''
        )
        if not feature_query_text:
            self.get_logger().warn('查询特征缺少 query 身份，忽略。')
            return
        self.received_query_feature_text = feature_query_text
        self.received_query_feature = query_feat.copy()
        if feature_query_text != self.last_query_text:
            self.get_logger().warn(
                '忽略过期查询特征: '
                f'feature_query="{feature_query_text}", '
                f'active_query="{self.last_query_text}"')
            return
        self.last_query_feature = query_feat.copy()
        return self._try_clip_query(query_feat)

    def _try_clip_query(self, query_feat, log_failure=True):
        """Evaluate the active CLIP query against the current voxel snapshot."""
        self._record_query_attempt()
        query_class_idx = self.get_query_class_index()
        accepted_candidates = []
        feature_candidates = []
        candidate_count = 0
        class_rejected_count = 0
        color_rejected_count = 0

        for key, voxel in self.voxel_map.voxels.items():
            if voxel['feature_512'] is None or voxel['weight_sum'] < self.query_min_weight_sum:
                continue

            voxel_feat = voxel['feature_512']
            voxel_norm = np.linalg.norm(voxel_feat)
            if voxel_norm <= 1e-6:
                continue

            candidate_count += 1
            sim = float(np.dot(voxel_feat / voxel_norm, query_feat))
            if sim < self.query_min_similarity:
                continue
            color_score = self.score_query_color(
                voxel, self.last_query_color)
            if (
                color_score is not None
                and color_score < self.query_min_color_score
            ):
                color_rejected_count += 1
            class_prob = 0.0
            score = sim
            candidate = {
                'key': key,
                'pos': voxel['pos'],
                'similarity': sim,
                'class_probability': class_prob,
                'color_score': color_score or 0.0,
                'color_rgb': voxel.get('color_rgb'),
                'score': score,
                'evidence': voxel['weight_sum'],
            }
            feature_candidates.append(candidate)

            if query_class_idx is not None:
                probs = self.voxel_map.get_evidence_probabilities(key)
                class_prob = float(probs[query_class_idx])
                if (
                    class_prob < self.query_min_class_prob
                    or (
                        self.query_require_class_argmax
                        and int(np.argmax(probs)) != query_class_idx
                    )
                ):
                    class_rejected_count += 1
                    continue
                score = (
                    self.query_feature_weight * sim
                    + self.query_class_weight * class_prob
                )
                candidate = dict(candidate)
                candidate['class_probability'] = class_prob
                candidate['score'] = score
            accepted_candidates.append(candidate)

        used_fallback = False
        selected = self.select_query_cluster(
            accepted_candidates,
            query_class_idx=query_class_idx,
            query_color=self.last_query_color,
        )
        if selected is None and self.query_allow_feature_fallback:
            used_fallback = True
            selected = self.select_query_cluster(
                feature_candidates,
                query_class_idx=query_class_idx,
                query_color=self.last_query_color,
            )

        if selected is not None:
            if used_fallback:
                self.get_logger().warn(
                    f'query="{self.last_query_text}" 没有体素通过类别概率阈值 '
                    f'({class_rejected_count}/{candidate_count} rejected, '
                    f'min_class_prob={self.query_min_class_prob:.2f})，'
                    '改用 CLIP 特征相似度兜底。')
            published = self._try_ranked_query_goals(
                selected, query_class_idx, query_source='clip')
            self.query_retry_pending = (
                not published
                and getattr(self, 'projection_calibration_verified', False)
            )
            return published
        if log_failure:
            self.get_logger().warn(
                f'🔍 未找到合适目标。query="{self.last_query_text}", '
                f'候选体素={candidate_count}, 类别阈值过滤={class_rejected_count}, '
                f'低颜色分数体素={color_rejected_count}')
        return False

    def retry_pending_query(self):
        """Retry one unresolved query after the semantic map grows."""
        if not self.query_retry_pending or not self.last_query_text:
            return False
        if not self._query_retry_allowed():
            return False
        if self.semantic_backend == 'segformer':
            if self.last_query_class_idx is None:
                return False
            return self.query_class_cb(
                self.last_query_class_idx,
                self.last_query_color,
                log_failure=False,
            )
        if self.last_query_feature is None:
            return False
        return self._try_clip_query(
            self.last_query_feature,
            log_failure=False,
        )

    def _should_process_frame(self):
        self.frame_count += 1
        return self.frame_count % self.frame_stride == 0

    def clip_sync_callback(self, pc_msg, clip_frame_msg, source_image_msg):
        """Fuse one Header-bearing atomic CLIP frame with its source RGB."""
        if not self._should_process_frame():
            return
        try:
            if not self._same_image_header(
                clip_frame_msg.header, source_image_msg.header
            ):
                self.get_logger().warn(
                    'CLIP frame and source RGB do not share the same Header; '
                    'refusing a cross-frame fusion.')
                return
            clip_frame = float32_image_to_array(
                clip_frame_msg,
                expected_channels=self.num_classes + self.feat_dim,
            )
            if clip_frame.shape[:2] != (self.grid_rows, self.grid_cols):
                self.get_logger().warn(
                    'CLIP frame grid shape mismatch: '
                    f'{clip_frame.shape[:2]} != '
                    f'{(self.grid_rows, self.grid_cols)}')
                return
            logits_grid = clip_frame[..., :self.num_classes]
            features_grid = clip_frame[..., self.num_classes:]
            cv_img = self.bridge.imgmsg_to_cv2(
                source_image_msg, desired_encoding='rgb8')
            cv_img = np.asarray(cv_img)
            if cv_img.ndim != 3 or cv_img.shape[2] < 3:
                self.get_logger().warn(
                    f'CLIP source image must be RGB; got {cv_img.shape}')
                return
            height, width = cv_img.shape[:2]
            patch_h = height // self.grid_rows
            patch_w = width // self.grid_cols
            if patch_h <= 0 or patch_w <= 0:
                self.get_logger().warn(
                    f'图像尺寸过小，无法切成 {self.grid_rows}x{self.grid_cols}: '
                    f'{width}x{height}')
                return

            def semantic_lookup(valid_u, valid_v):
                grid_r = np.clip(
                    valid_v // patch_h, 0, self.grid_rows - 1)
                grid_c = np.clip(
                    valid_u // patch_w, 0, self.grid_cols - 1)
                logits = logits_grid[grid_r, grid_c]
                features = features_grid[grid_r, grid_c]
                colors = cv_img[valid_v, valid_u, :3]
                return logits, features, colors

            self._process_semantic_frame(
                pc_msg, height, width, semantic_lookup, source_image_msg.header,
                **self._trace_images(cv_img))
        except Exception as exc:
            self.get_logger().error(f'CLIP 投影融合出错: {exc}')

    @staticmethod
    def _same_image_header(first, second):
        """Return whether two semantic products came from the same image."""
        return (
            int(first.stamp.sec) == int(second.stamp.sec)
            and int(first.stamp.nanosec) == int(second.stamp.nanosec)
            and normalize_frame_id(first.frame_id)
            == normalize_frame_id(second.frame_id)
        )

    def segformer_posterior_sync_callback(
        self,
        pc_msg,
        posterior_msg,
        source_image_msg,
    ):
        """Fuse an atomic full project posterior and its synchronized RGB."""
        if not self._should_process_frame():
            return
        try:
            if not self._same_image_header(
                posterior_msg.header,
                source_image_msg.header,
            ):
                self.get_logger().warn(
                    'SegFormer posterior and source RGB do not share the '
                    'same Header; refusing a cross-frame fusion.')
                return
            if self.semantic_capability is None:
                self.get_logger().warn(
                    'SegFormer capability not ready; refusing semantic fusion.',
                    throttle_duration_sec=5.0,
                )
                return
            posterior = posterior_image_to_array(
                posterior_msg,
                expected_classes=self.num_classes,
            )
            source_image = self.bridge.imgmsg_to_cv2(
                source_image_msg, desired_encoding='rgb8')
            source_image = np.asarray(source_image)
            if source_image.ndim != 3 or source_image.shape[2] < 3:
                self.get_logger().warn(
                    'SegFormer source image must be an RGB image; got '
                    f'{source_image.shape}')
                return
            height, width = source_image.shape[:2]

            def semantic_lookup(valid_u, valid_v):
                probabilities = sample_posterior_bilinear(
                    posterior,
                    valid_u,
                    valid_v,
                    source_width=width,
                    source_height=height,
                )
                logits = posterior_probabilities_to_logits(probabilities)
                colors = source_image[valid_v, valid_u, :3]
                return logits, None, colors

            self._process_semantic_frame(
                pc_msg, height, width, semantic_lookup, source_image_msg.header,
                **self._trace_images(source_image, posterior))
        except Exception as exc:
            self.get_logger().error(
                f'SegFormer full-posterior fusion failed: {exc}')

    def segformer_sync_callback(
        self,
        pc_msg,
        class_mask_msg,
        confidence_msg,
        source_image_msg,
    ):
        """Fuse the legacy hard mask/confidence SegFormer interface."""
        if not self._should_process_frame():
            return
        if self.semantic_capability is None:
            self.get_logger().warn(
                'SegFormer capability not ready; refusing semantic fusion.',
                throttle_duration_sec=5.0,
            )
            return
        try:
            if not (
                self._same_image_header(
                    class_mask_msg.header, source_image_msg.header)
                and self._same_image_header(
                    confidence_msg.header, source_image_msg.header)
            ):
                self.get_logger().warn(
                    'SegFormer mask, confidence and source RGB do not share '
                    'the same Header; refusing a cross-frame fusion.')
                return
            class_mask = self.bridge.imgmsg_to_cv2(
                class_mask_msg, desired_encoding='mono8')
            confidence = self.bridge.imgmsg_to_cv2(
                confidence_msg, desired_encoding='32FC1')
            source_image = self.bridge.imgmsg_to_cv2(
                source_image_msg, desired_encoding='rgb8')
            class_mask = np.asarray(class_mask)
            confidence = np.asarray(confidence)
            source_image = np.asarray(source_image)
            if class_mask.ndim == 3:
                class_mask = class_mask[..., 0]
            if confidence.ndim == 3:
                confidence = confidence[..., 0]
            if class_mask.shape != confidence.shape:
                self.get_logger().warn(
                    'SegFormer class_mask 和 confidence 尺寸不一致: '
                    f'{class_mask.shape} != {confidence.shape}')
                return
            height, width = class_mask.shape
            if source_image.shape[:2] != (height, width):
                self.get_logger().warn(
                    'SegFormer source image 尺寸不一致: '
                    f'{source_image.shape[:2]} != {(height, width)}')
                return

            def semantic_lookup(valid_u, valid_v):
                logits = segmentation_to_logits(
                    class_mask[valid_v, valid_u],
                    confidence[valid_v, valid_u],
                    self.num_classes,
                    self.segformer_unknown_probability_floor,
                )
                colors = source_image[valid_v, valid_u, :3]
                return logits, None, colors

            self._process_semantic_frame(
                pc_msg, height, width, semantic_lookup, source_image_msg.header,
                **self._trace_images(source_image))
        except Exception as exc:
            self.get_logger().error(f'SegFormer 投影融合出错: {exc}')

    def _trace_images(self, rgb, posterior=None):
        if getattr(self, 'fusion_trace', None) is None:
            return {}
        return {'diagnostics': {'rgb': rgb, 'posterior': posterior}}

    def _process_semantic_frame(
        self,
        pc_msg,
        height,
        width,
        semantic_lookup,
        source_header,
        diagnostics=None,
    ):
        """Project one synchronized frame and fuse it once historical TF exists."""
        source_ns = (
            int(source_header.stamp.sec) * 1_000_000_000
            + int(source_header.stamp.nanosec))
        if source_ns <= 0:
            self.get_logger().warn('丢弃无源图像时间戳的语义帧。')
            return False
        if self.require_camera_info and not self.camera_info_received:
            if not self.camera_info_wait_warned:
                self.get_logger().warn(
                    f'等待必需的 CameraInfo: {self.camera_info_topic}；'
                    '收到有效内参前不进行 LiDAR-图像投影。')
                self.camera_info_wait_warned = True
            return False
        motion_reliability, angular_rms, acceleration_deviation = (
            self.compute_motion_reliability(pc_msg.header.stamp))

        if self.pointcloud_type == 'livox_custom':
            points_3d = self.parse_livox_msg(pc_msg)
        else:
            points_3d = self.parse_pointcloud2_msg(pc_msg)
        if len(points_3d) == 0:
            return
        total_points = len(points_3d)

        valid_mask, u, v = self.project_points(points_3d, height, width)
        valid_points = points_3d[valid_mask]
        valid_u = u[valid_mask]
        valid_v = v[valid_mask]
        if len(valid_points) == 0:
            return

        sensor_ranges = np.linalg.norm(valid_points, axis=1)
        (
            per_point_logits,
            per_point_feats,
            per_point_colors,
        ) = semantic_lookup(valid_u, valid_v)
        per_point_logits = np.asarray(per_point_logits, dtype=np.float32)
        if per_point_logits.shape != (len(valid_points), self.num_classes):
            raise ValueError(
                'semantic logits shape mismatch: '
                f'{per_point_logits.shape} != '
                f'({len(valid_points)}, {self.num_classes})')

        density = compute_local_point_density(valid_points, 0.3)
        density_reliability = compute_density_reliability(
            density, self.density_scale)
        range_reliability = compute_range_reliability(
            sensor_ranges, self.range_scale_m)

        radial_distance = compute_normalized_view_radius(
            valid_u,
            valid_v,
            width,
            height,
        )
        view_reliability = compute_view_reliability(
            radial_distance, self.view_edge_penalty)

        (
            _point_probabilities,
            _semantic_entropy,
            semantic_reliability,
        ) = compute_semantic_reliability(
            per_point_logits,
            self.num_classes,
            self.semantic_confidence_floor,
        )
        reliability = combine_reliability(
            motion_reliability,
            density_reliability,
            range_reliability,
            view_reliability,
            semantic_reliability,
        )

        source_frame = resolve_pointcloud_frame(
            self.pointcloud_frame,
            pc_msg.header.frame_id,
            self.base_frame,
        )
        target_frame = normalize_frame_id(self.odom_frame)
        stamp = Time.from_msg(pc_msg.header.stamp)
        frame_data = {
            'points': valid_points,
            'reliability': reliability,
            'logits': per_point_logits,
            'features': per_point_feats,
            'colors': per_point_colors,
            'stamp_msg': pc_msg.header.stamp,
            'source_id': (normalize_frame_id(source_header.frame_id), source_ns),
            'total_points': total_points,
            'motion_reliability': motion_reliability,
            'angular_rms': angular_rms,
            'acceleration_deviation': acceleration_deviation,
            'source_frame': source_frame,
            'target_frame': target_frame,
        }
        confirmation = getattr(self, 'confirmation', None)
        needs_view = confirmation is not None and confirmation.policy.mode != 'none'
        if diagnostics is not None or needs_view:
            camera_points = (self.T_lidar2cam[:3, :3] @ valid_points.T).T + self.T_lidar2cam[:3, 3]
            geometry = dict(pixel_u=valid_u, pixel_v=valid_v, camera_depth=camera_points[:, 2],
                            camera_matrix=scale_camera_matrix(
                                self.K, self.camera_info_width, self.camera_info_height,
                                width, height),
                            lidar_to_camera=self.T_lidar2cam.copy(), image_shape=(height, width),
                            source_frame=source_frame)
            frame_data['camera_geometry'] = geometry
            if diagnostics is not None:
                diagnostics.update(geometry)
                frame_data['diagnostics'] = diagnostics

        if stamp.nanoseconds == 0:
            self.consecutive_tf_drops += 1
            self.get_logger().warn(
                '丢弃无时间戳点云，避免用处理时刻污染语义地图: '
                f'source={source_frame}, target={target_frame}')
            return False

        try:
            transformed_points = self._transform_semantic_points(
                valid_points,
                target_frame,
                source_frame,
                stamp,
            )
        except Exception as exc:
            self._queue_pending_tf_frame(
                frame_data,
                target_frame,
                source_frame,
                stamp,
                exc,
            )
            return False

        self._fuse_projected_semantic_frame(
            frame_data,
            transformed_points,
        )
        if self.consecutive_tf_drops:
            self.get_logger().info(
                '点云历史TF已恢复，等待帧重新进入融合。')
            self.consecutive_tf_drops = 0
        return True

    def _transform_semantic_points(
        self,
        points,
        target_frame,
        source_frame,
        stamp,
    ):
        """Transform points at their sensor timestamp without a latest-TF fallback."""
        matrix = self._points_transform_matrix(target_frame, source_frame, stamp)
        return (matrix[:3, :3] @ points.T).T + matrix[:3, 3]

    def _points_transform_matrix(self, target_frame, source_frame, stamp):
        if source_frame == target_frame:
            return np.eye(4)
        # Waiting inside a callback prevents a single-threaded executor from
        # receiving the future TF. Missing transforms are retried by a timer.
        transform = self.tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            stamp,
            timeout=Duration(seconds=0.0),
        )
        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ])
        quaternion = [
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ]
        matrix = np.eye(4)
        matrix[:3, :3] = R.from_quat(quaternion).as_matrix()
        matrix[:3, 3] = translation
        return matrix

    def _queue_pending_tf_frame(
        self,
        frame_data,
        target_frame,
        source_frame,
        stamp,
        error,
    ):
        """Queue a bounded semantic frame until its historical TF arrives."""
        self.consecutive_tf_drops += 1
        if self.tf_retry_queue_size <= 0:
            if (
                self.consecutive_tf_drops <= 3
                or self.consecutive_tf_drops % 20 == 0
            ):
                self.get_logger().warn(
                    '历史TF不可用且重试队列已禁用，丢弃语义帧: '
                    f'{target_frame}<-{source_frame}, error={error}')
            return

        if len(self.pending_tf_frames) >= self.tf_retry_queue_size:
            self.pending_tf_frames.popleft()
            self.tf_queue_drop_count += 1
        self.pending_tf_frames.append({
            'queued_at_ns': self.get_clock().now().nanoseconds,
            'target_frame': target_frame,
            'source_frame': source_frame,
            'stamp': stamp,
            'frame_data': frame_data,
        })
        if (
            self.consecutive_tf_drops <= 3
            or self.consecutive_tf_drops % 20 == 0
        ):
            stamp_sec = stamp.nanoseconds / 1e9
            self.get_logger().warn(
                '点云时刻的历史TF尚未到达，语义帧已进入有界重试队列: '
                f'{target_frame}<-{source_frame} at {stamp_sec:.6f}s, '
                f'queue={len(self.pending_tf_frames)}/'
                f'{self.tf_retry_queue_size}, error={error}')

    def retry_pending_tf_frames(self):
        """Retry one queued frame per timer tick after TF callbacks can run."""
        if not self.pending_tf_frames:
            return
        pending = self.pending_tf_frames.popleft()
        age_sec = max(
            0.0,
            (self.get_clock().now().nanoseconds - pending['queued_at_ns'])
            / 1e9,
        )
        if age_sec > self.tf_retry_max_age_sec:
            self.tf_queue_drop_count += 1
            self.get_logger().warn(
                '语义帧等待历史TF超时，已安全丢弃: '
                f'age={age_sec:.2f}s, total_dropped='
                f'{self.tf_queue_drop_count}')
            return
        try:
            transformed_points = self._transform_semantic_points(
                pending['frame_data']['points'],
                pending['target_frame'],
                pending['source_frame'],
                pending['stamp'],
            )
        except Exception:
            # Rotate an unavailable historical transform to the back.  A
            # permanently missing old frame must not block newer frames whose
            # transforms have already arrived.
            self.pending_tf_frames.append(pending)
            return

        self._fuse_projected_semantic_frame(
            pending['frame_data'],
            transformed_points,
        )
        if self.consecutive_tf_drops:
            self.get_logger().info(
                '历史TF已到达，排队语义帧已恢复融合: '
                f'remaining={len(self.pending_tf_frames)}')
            self.consecutive_tf_drops = 0

    def _update_query_source_index(self, source_id, observation_ns):
        """Retry image-time provenance once later TF arrives, without refusion."""
        source_index = getattr(self, 'query_source_index', None)
        if source_index is None:
            return
        updates = self.voxel_map.last_effective_updates
        if updates:
            self.pending_query_sources.append((tuple(source_id), observation_ns,
                {k: (e, p.copy()) for k, (e, p) in updates.items()}))
        for _ in range(len(self.pending_query_sources)):
            identity, cloud_ns, contributions = self.pending_query_sources.popleft()
            image_stamp = Time(nanoseconds=int(identity[1]))
            try:
                base_pose = self._points_transform_matrix(
                    self.odom_frame, self.base_frame, image_stamp)
                camera_pose = self._points_transform_matrix(
                    self.odom_frame, identity[0], image_stamp)
            except Exception:
                if (observation_ns - identity[1]) / 1e9 <= self.tf_retry_max_age_sec:
                    self.pending_query_sources.append((identity, cloud_ns, contributions))
            else:
                source_index.record(identity, base_pose, camera_pose, contributions, cloud_ns)

    def _fuse_projected_semantic_frame(self, frame_data, valid_points):
        """Fuse an already projected frame in the odometry coordinate frame."""
        stamp_msg = frame_data['stamp_msg']
        observation_ns = (
            int(stamp_msg.sec) * 1_000_000_000 + int(stamp_msg.nanosec))
        if observation_ns <= 0:
            self.get_logger().warn(
                '丢弃无观测时刻的语义帧，拒绝使用处理时刻替代。')
            return False
        latest_ns = getattr(self, 'latest_observation_ns', None)
        if latest_ns is not None and observation_ns < latest_ns:
            self.get_logger().warn(
                '丢弃迟到的旧语义帧，避免连续时间证据回退: '
                f'observation={observation_ns / 1e9:.6f}s, '
                f'latest={latest_ns / 1e9:.6f}s')
            return False
        # Keep ordering protection even when every voxel rejects a copied image.
        self.latest_observation_ns = observation_ns
        new_count, updated_count = self.voxel_map.update(
            points=valid_points,
            reliability=frame_data['reliability'],
            logits=frame_data['logits'],
            features=frame_data['features'],
            colors=frame_data['colors'],
            timestamp_sec=observation_ns / 1e9,
            source_id=frame_data['source_id'],
        )
        self._update_query_source_index(frame_data['source_id'], observation_ns)
        if 'camera_geometry' in frame_data:
            matrix = self._points_transform_matrix(
                frame_data['target_frame'], frame_data['source_frame'],
                Time.from_msg(frame_data['stamp_msg']))
            frame_data['camera_geometry']['source_to_map'] = matrix
            if 'diagnostics' in frame_data:
                frame_data['diagnostics']['source_to_map'] = matrix
        confirmation = getattr(self, 'confirmation', None)
        if confirmation is not None:
            confirmation.on_observation(frame_data, self.voxel_map.last_effective_updates)
        trace = getattr(self, 'fusion_trace', None)
        if trace is not None:
            trace.observation(frame_data, valid_points, observation_ns, (new_count, updated_count),
                              self.get_clock().now().nanoseconds / 1e9)
        if not (new_count or updated_count):
            return False
        self.latest_fused_observation_ns = observation_ns
        self.fused_frame_count += 1
        self.retry_pending_query()

        # Dropped TF frames must not consume the publication cadence.
        if self.fused_frame_count % self.entropy_publish_every_n_processed == 0:
            self.publish_entropy_data()

        if self.fused_frame_count % self.cloud_publish_stride == 0:
            sem_pts, unc_pts = self.voxel_map.get_visualization_clouds()
            if len(sem_pts) > 0:
                uncertainty_values = np.asarray(
                    [point[3] for point in unc_pts], dtype=np.float32) / 255.0
                mean_uncertainty = float(np.mean(uncertainty_values))
                high_uncertainty_ratio = float(np.mean(
                    uncertainty_values >= 0.75))
                header = Header()
                header.stamp = frame_data['stamp_msg']
                header.frame_id = self.odom_frame
                self.pub_semantic.publish(
                    self.create_cloud_msg(header, sem_pts))
                self.pub_uncertainty.publish(
                    self.create_cloud_msg(header, unc_pts))
                self.get_logger().info(
                    f'投影并融合 {len(valid_points)}/'
                    f'{frame_data["total_points"]} 个3D点 '
                    f'({len(valid_points) / frame_data["total_points"]:.1%}): '
                    f'backend={self.semantic_backend}, '
                    f'uncertainty_mean={mean_uncertainty:.2f}, '
                    f'high_uncertainty={high_uncertainty_ratio:.1%}, '
                    f'motion={frame_data["motion_reliability"]:.2f}, '
                    f'angular_rms={frame_data["angular_rms"]:.2f}rad/s, '
                    f'accel_dev='
                    f'{frame_data["acceleration_deviation"]:.2f}m/s^2')
        return True

    def create_cloud_msg(self, header, points_rgb):
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(points_rgb)
        msg.is_dense = False
        msg.is_bigendian = False
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        buffer = bytearray(msg.row_step)

        for i, p in enumerate(points_rgb):
            r, g, b = int(p[3]), int(p[4]), int(p[5])
            rgb_int = (r << 16) | (g << 8) | b
            rgb_float = struct.unpack('f', struct.pack('I', rgb_int))[0]
            struct.pack_into(
                'ffff', buffer, i * 16, p[0], p[1], p[2], rgb_float)

        msg.data = bytes(buffer)
        return msg

    def publish_entropy_data(self):
        """
        Publish entropy as xyz plus float32 intensity.

        Voxel confidence is converted back to equivalent entropy for the
        active-perception controller.
        """
        observation_ns = self.latest_fused_observation_ns
        if not self.voxel_map.voxels or observation_ns is None:
            return

        H_max = np.log(self.voxel_map.K)
        pts = []
        for key, voxel in self.voxel_map.voxels.items():
            # 跳过未被有效观测的体素 (置信度还未建立)
            if voxel['weight_sum'] < 0.1:
                continue
            pos = voxel['pos']
            _, _, uncertainty = self.voxel_map.get_uncertainty(key)
            equivalent_entropy = uncertainty * H_max
            pts.append([
                float(pos[0]),
                float(pos[1]),
                float(pos[2]),
                float(equivalent_entropy),
            ])

        if len(pts) == 0:
            return

        header = Header()
        # Downstream freshness checks need observation age, including TF delay.
        header.stamp = Time(nanoseconds=observation_ns).to_msg()
        header.frame_id = self.odom_frame

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg = pc2.create_cloud(header, fields, pts)
        self.pub_entropy_data.publish(msg)

    def publish_semantic_costmap(self):
        """Project the 3D semantic posterior into a fixed 2D Nav2 map."""
        # An empty map must also replace the previously latched obstacle grid.
        robot_position = self.get_robot_position()
        if robot_position is None:
            if not getattr(self, 'costmap_tf_warned', False):
                self.get_logger().warn(
                    '无法获取机器人基座位姿，无法安全应用相对高度过滤；'
                    '本轮不发布 semantic costmap。')
                self.costmap_tf_warned = True
            return False
        if getattr(self, 'costmap_tf_warned', False):
            self.get_logger().info('机器人基座 TF 已恢复，继续发布 semantic costmap。')
            self.costmap_tf_warned = False

        voxel_size = self.voxel_map.voxel_size
        width = int(self.cost_map_size_m / voxel_size)
        height = int(self.cost_map_size_m / voxel_size)

        # 像素索引偏移：voxel 索引 ix 对应世界 ix*voxel_size，减 origin 再除分辨率
        ox_idx = int(self.cost_map_origin_x / voxel_size)
        oy_idx = int(self.cost_map_origin_y / voxel_size)

        # 初始化全 -1 (未知)
        cost_data = [-1] * (width * height)

        # 把 3D 语义拍扁到 2D 网格
        for key, voxel in self.voxel_map.voxels.items():
            # 跳过未充分观测的体素，避免 CLIP 第一帧瞎猜污染地图
            if voxel['weight_sum'] < 1.0:
                continue

            ix, iy, iz = key
            relative_height = float(voxel['pos'][2] - robot_position[2])
            if not (
                self.costmap_min_height_m
                <= relative_height
                <= self.costmap_max_height_m
            ):
                continue
            confidence = self.voxel_map.get_confidence(key)
            if confidence < self.costmap_min_confidence:
                continue
            best_class = int(np.argmax(self.voxel_map.get_probabilities(key)))
            cost_value = int(self.semantic_cost_dict.get(best_class, -1))

            px = ix - ox_idx
            py = iy - oy_idx
            if 0 <= px < width and 0 <= py < height:
                idx = py * width + px
                # 取最大危险值，例如 road 单元里观测到 person/car 时保留高代价。
                if cost_data[idx] < cost_value:
                    cost_data[idx] = cost_value

        # The selected goal is already a verified road voxel. Clear only a
        # small semantic-map neighborhood; geometric obstacle layers remain active.
        if self.current_goal_key is not None:
            gx = self.current_goal_key[0] - ox_idx
            gy = self.current_goal_key[1] - oy_idx
            goal_clearance = max(1, int(np.ceil(0.2 / voxel_size)))
            for dx in range(-goal_clearance, goal_clearance + 1):
                for dy in range(-goal_clearance, goal_clearance + 1):
                    nx, ny = gx + dx, gy + dy
                    if 0 <= nx < width and 0 <= ny < height:
                        cost_data[ny * width + nx] = 0

        rx = int(np.floor(robot_position[0] / voxel_size)) - ox_idx
        ry = int(np.floor(robot_position[1] / voxel_size)) - oy_idx
        robot_clearance = max(
            1, int(np.ceil(self.costmap_robot_clearance_m / voxel_size)))
        for dx in range(-robot_clearance, robot_clearance + 1):
            for dy in range(-robot_clearance, robot_clearance + 1):
                nx, ny = rx + dx, ry + dy
                if 0 <= nx < width and 0 <= ny < height:
                    cost_data[ny * width + nx] = 0

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.odom_frame
        msg.info.resolution = float(voxel_size)
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.position.x = float(self.cost_map_origin_x)
        msg.info.origin.position.y = float(self.cost_map_origin_y)
        msg.data = cost_data
        self.semantic_cost_pub.publish(msg)

        # Legacy publication is opt-in so map_server/SLAM/AMCL can own /map.
        if self.map_pub is not None:
            map_msg = OccupancyGrid()
            map_msg.header = msg.header
            map_msg.info = msg.info
            map_msg.data = cost_data
            self.map_pub.publish(map_msg)
        return True


def main():
    rclpy.init()
    node = GABsvmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    except RuntimeError as exc:
        # A pending Livox take can fail after SIGINT closes the ROS context.
        shutdown_take_error = (
            'Unable to convert call argument to Python object '
            '(compile in debug mode for details)'
        )
        if rclpy.ok() or str(exc) != shutdown_take_error:
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Project synchronized detections into the Go2 odometry frame."""

from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from functools import partial
import json
import os
from pathlib import Path
import time
from unittest.mock import patch

import cv2
from cv_bridge import CvBridge
from livox_ros_driver2.msg import CustomMsg
import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from semantic_mapping.runtime.semantic_projection import (
    parse_livox_points, project_points_pinhole, resolve_pointcloud_frame,
)
from semantic_mapping.runtime.timing import Timing

from .verification import (
    CLASSES, DEFAULT_VERIFICATION_PARTITION, FRAME_COUNT, PARTITION_FILENAME,
    PARTITION_VARIANTS, THETA, WAIT_SIM_SEC, WORDS,
    load_verification_partition, projection_box, transform, verify_frame, viewpoint_verdict,
    viewpoint_score,
)


def object_cluster(points, camera):
    neighbors = cKDTree(points).query_ball_point(points, .15)
    core = [len(indices) >= 5 for indices in neighbors]
    labels = np.full(len(points), -1)
    count = 0
    for index, is_core in enumerate(core):
        if not is_core or labels[index] >= 0:
            continue
        pending = [index]
        labels[index] = count
        while pending:
            current = pending.pop()
            for other in neighbors[current]:
                if labels[other] < 0:
                    labels[other] = count
                    if core[other]:
                        pending.append(other)
        count += 1
    groups = [points[labels == index] for index in range(count)]
    if not groups:
        return points[:0]
    largest = max(map(len, groups))
    return min((g for g in groups if len(g) >= largest * .5),
               key=lambda g: np.median(np.linalg.norm(g - camera, axis=1)))


def lift(box, xy, xyz, camera, floor):
    start, end = np.asarray(box, dtype=float).reshape(2, 2)
    margin = .1 * (end - start)
    inside = ((xy >= start + margin) & (xy <= end - margin)).all(axis=1)
    points = xyz[inside & (xyz[:, 2] > floor + .05)]
    if len(points) < 10:
        return None
    selected = object_cluster(points, camera)
    if len(selected) < 10:
        return None
    return dict(centroid=selected.mean(axis=0).tolist(),
                aabb=[selected.min(axis=0).tolist(), selected.max(axis=0).tolist()],
                points=len(selected))


class Detector(Node):
    def __init__(self):
        super().__init__('ovn_detector_node')
        self.timing = Timing('ovn_detector')
        config = self.declare_parameter('ovn_config', '').value
        weights = self.declare_parameter('weights', '').value
        record_dir = self.declare_parameter('record_dir', '').value
        vocab_path = self.declare_parameter('verification_vocabulary', '').value
        verify_policy = self.declare_parameter('verify_policy', 'none').value
        self.verification_partition = self.declare_parameter(
            'verification_partition', DEFAULT_VERIFICATION_PARTITION).value
        if self.verification_partition not in PARTITION_VARIANTS:
            raise ValueError(f'Unknown verification partition: {self.verification_partition}')
        self.partition_table = (
            load_verification_partition(Path(vocab_path).with_name(PARTITION_FILENAME))
            if verify_policy != 'none' and self.verification_partition != 'P0' else None
        )
        cache = Path(weights).parent.parent
        params = yaml.safe_load(Path(config).read_text())
        self.odom = 'odom'
        self.base = params['base_frame']
        self.cloud_frame = params['pointcloud_frame']
        self.floor_reference = params['floor_reference_m']
        self.K = np.asarray(params['camera_k']).reshape(3, 3)
        self.T_lidar2cam = np.eye(4)
        self.T_lidar2cam[:3, :3] = Rotation.from_quat(params['lidar_to_camera_quaternion']).as_matrix()
        self.T_lidar2cam[:3, 3] = params['lidar_to_camera_translation']
        os.environ.update(YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false',
                          YOLO_CONFIG_DIR=str(cache / 'ultralytics'))
        import clip
        from ultralytics import YOLOWorld
        self.model = YOLOWorld(weights).to('cuda')
        self.verifier = YOLOWorld(weights).to('cuda') if verify_policy != 'none' else None
        with patch.object(clip, 'load', partial(clip.load, download_root=str(cache / 'clip'))):
            self.model.set_classes(list(WORDS))
            if self.verifier is not None:
                self.verifier.set_classes(json.loads(Path(vocab_path).read_text()))

        self.records = Path(record_dir) if record_dir else None
        if self.records is not None:
            (self.records / 'rgb').mkdir(parents=True, exist_ok=True)
            (self.records / 'frames.jsonl').touch()
            (self.records / 'verify.jsonl').touch()
        self.verification = None
        self.verify_worker = None
        if self.verifier is not None:
            self.verify_worker = ThreadPoolExecutor(max_workers=1)
            self.verify_results = self.create_publisher(String, '/ovn/verify_result', 10)
            self.create_subscription(String, '/ovn/verify_request', self.verify_request, 10)

        self.bridge = CvBridge()
        self.tf = Buffer(cache_time=Duration(seconds=params['tf_buffer_cache_sec']))
        self.listener = TransformListener(self.tf, self)
        self.rgb = message_filters.Subscriber(self, Image, params['image_topic'],
                                              qos_profile=qos_profile_sensor_data)
        self.cloud = message_filters.Subscriber(self, CustomMsg, params['pointcloud_topic'],
                                                qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.cloud, self.rgb], params['sync_queue_size'], params['sync_slop'])
        self.sync.registerCallback(self.pair)
        self.pairs = deque(maxlen=params['sync_queue_size'])
        self.last_stamp = -1
        self.discards = Counter()
        self.runtimes = []
        self.processed = 0
        self.observations = self.create_publisher(String, '/ovn/observations', 10)
        self.stats = self.create_publisher(String, '/ovn/detector_stats', 10)
        self.started = None
        self.create_timer(.2, self.process)
        self.create_timer(2., self.publish_stats)

    def pair(self, cloud, image):
        stamp = Time.from_msg(image.header.stamp).nanoseconds
        if stamp > self.last_stamp:
            self.pairs.append((stamp, cloud, image))

    def ready_pair(self, collecting):
        after = self.last_stamp
        if collecting:
            after = max(after, self.verification['requested_ns'])
        eligible = (pair for pair in self.pairs if pair[0] > after)
        for stamp, cloud, image in sorted(eligible, key=lambda pair: pair[0],
                                          reverse=not collecting):
            frame = resolve_pointcloud_frame(self.cloud_frame, cloud.header.frame_id, self.base)
            cloud_time = Time.from_msg(cloud.header.stamp)
            image_time = Time.from_msg(image.header.stamp)
            try:
                lidar = transform(self.tf.lookup_transform(self.odom, frame, cloud_time))
                camera = transform(self.tf.lookup_transform(
                    self.odom, image.header.frame_id.lstrip('/'), image_time))
                base_position, _ = transform(self.tf.lookup_transform(self.odom, self.base, cloud_time))
            except TransformException:
                continue
            return stamp, cloud, image, lidar, camera, base_position
        if self.pairs and self.pairs[-1][0] > self.last_stamp:
            self.discards['historical_tf_pending'] += 1

    def verify_request(self, message):
        self.clear_verification()
        self.verification = dict(request=json.loads(message.data),
                                 requested_ns=self.get_clock().now().nanoseconds, frames=[])

    def clear_verification(self):
        if self.verification is not None:
            for _, future in self.verification['frames']:
                if future is not None:
                    future.cancel()
        self.verification = None

    def append_record(self, name, value):
        if self.records is not None:
            with (self.records / name).open('a') as stream:
                stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False) + '\n')

    @staticmethod
    def detection_records(result, detected):
        return [dict(box=[float(v) for v in box], score=float(score),
                     label=result.names[int(index)]) for *box, score, index in detected]

    def record_frame(self, stamp, bgr, detections, inference_ms):
        filename = f'rgb/{stamp}.jpg'
        if self.records is not None:
            if not cv2.imwrite(str(self.records / filename), bgr, [cv2.IMWRITE_JPEG_QUALITY, 85]):
                raise OSError(f'Could not write {filename}')
            self.append_record('frames.jsonl', dict(stamp_ns=stamp, rgb=filename,
                                                    detections=detections, v0_ms=inference_ms))
        return filename

    def predict_expanded(self, bgr, stamp, waiting):
        started = time.time_ns()
        self.timing.emit('v2_begin', wall_ns=started, image_ns=stamp, queue_waiting_at_submit=waiting)
        result = self.verifier.predict(bgr, device=0, imgsz=640, conf=.25, verbose=False)[0]
        expanded = self.detection_records(result, result.boxes.data.cpu().numpy())
        self.timing.emit('v2', start_wall_ns=started, image_ns=stamp, queue_waiting_at_submit=waiting)
        return expanded

    def capture_verification_frame(self, stamp, bgr, camera, v0, filename):
        frames = self.verification['frames']
        request = self.verification['request']
        height, width = bgr.shape[:2]
        projected = projection_box(request['aabb'], *camera, self.K, width, height)
        waiting = sum(future is not None and not (future.running() or future.done())
                      for _, future in frames) if self.timing else None
        future = (self.verify_worker.submit(self.predict_expanded, bgr.copy(), stamp, waiting)
                  if projected is not None else None)
        frames.append((dict(stamp_ns=stamp, rgb=filename, projected_box=projected, v0=v0), future))

    def poll_verification(self):
        pending = self.verification
        if pending is None:
            return
        frames = pending['frames']
        if len(frames) == FRAME_COUNT and all(future is None or future.done() for _, future in frames):
            request = pending['request']
            verified = []
            for frame, future in frames:
                expanded = future.result() if future is not None else []
                decision = verify_frame(request['category'], frame['projected_box'], frame.pop('v0'),
                                        expanded, verification_partition=self.verification_partition,
                                        partition_table=self.partition_table)
                verified.append(dict(frame, v2_detections=expanded, **decision))
            response = dict(request, verdict=viewpoint_verdict(verified), frames=verified)
            response.update(s=viewpoint_score(verified), verification_partition=self.verification_partition,
                            theta=THETA)
            self.append_record('verify.jsonl', response)
            self.verify_results.publish(String(data=json.dumps(response, ensure_ascii=False)))
            self.verification = None
        elif self.get_clock().now().nanoseconds - pending['requested_ns'] >= WAIT_SIM_SEC * 1e9:
            self.clear_verification()

    def process(self):
        self.poll_verification()
        collecting = self.verification is not None and len(self.verification['frames']) < FRAME_COUNT
        pair = self.ready_pair(collecting)
        if pair is None:
            return
        stamp, cloud, image, lidar, camera, base_position = pair
        lidar_position, lidar_rotation = lidar
        camera_position, camera_rotation = camera
        self.last_stamp = stamp
        bgr = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        wall = time.time_ns() if self.timing else None
        if self.timing:
            self.timing.emit('v0_begin', wall_ns=wall, image_ns=stamp)
        begin = time.perf_counter()
        boxes = self.model.predict(bgr, device=0, imgsz=640, conf=.25, verbose=False)[0]
        detected = boxes.boxes.data.cpu().numpy()
        inference_ms = (time.perf_counter() - begin) * 1000
        self.runtimes.append(inference_ms)
        if self.timing:
            self.timing.emit('v0', start_wall_ns=wall, image_ns=stamp, inference_ms=inference_ms)
        if self.records is not None or collecting:
            v0 = self.detection_records(boxes, detected)
            filename = self.record_frame(stamp, bgr, v0, inference_ms)
            if collecting:
                self.capture_verification_frame(stamp, bgr, camera, v0, filename)
        self.processed += 1
        now = self.get_clock().now().nanoseconds / 1e9
        if self.started is None:
            self.started = now
        points = parse_livox_points(cloud)
        mask, u, v = project_points_pinhole(points, self.T_lidar2cam, self.K, *bgr.shape[:2])
        xyz = lidar_rotation.apply(points) + lidar_position
        if self.floor_reference > 0:
            floor = base_position[2] - self.floor_reference
        elif len(xyz):
            near = np.linalg.norm(xyz[:, :2] - base_position[:2], axis=1) < 2.
            floor = np.percentile(xyz[near, 2] if near.any() else xyz[:, 2], 5)
        else:
            return
        result = []
        pixels = np.column_stack((u[mask], v[mask]))
        for *box, score, index in detected:
            group = CLASSES.get(boxes.names[int(index)])
            if group is None:
                continue
            data = lift(box, pixels, xyz[mask], camera_position, floor)
            if data is None:
                self.discards['insufficient_object_points'] += 1
                continue
            result.append(dict(data, category=group, score=float(score), stamp_ns=stamp,
                               camera_position=camera_position.tolist(),
                               camera_orientation=camera_rotation.as_quat().tolist()))
        self.observations.publish(String(data=json.dumps(result)))
        if self.timing:
            self.timing.emit('observations', image_ns=stamp, instances=len(result))

    def publish_stats(self):
        if self.started is None:
            return
        span = self.get_clock().now().nanoseconds / 1e9 - self.started
        self.stats.publish(String(data=json.dumps(dict(
            frames=self.processed, hz=(self.processed - 1) / max(span, .001),
            median_ms=float(np.median(self.runtimes)), discards=dict(self.discards)))))


def main(args=None):
    rclpy.init(args=args)
    node = Detector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        # Humble can close the ROS context while a Livox sample is being taken.
        take_error = ('Unable to convert call argument to Python object '
                      '(compile in debug mode for details)')
        if rclpy.ok() or str(exc) != take_error:
            raise
    finally:
        if node.verify_worker is not None:
            node.verify_worker.shutdown(cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()

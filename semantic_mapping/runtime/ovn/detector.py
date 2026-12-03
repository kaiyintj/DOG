"""Project synchronized detections into the Go2 odometry frame."""

from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from functools import partial
import json
import os
from pathlib import Path
import time
from threading import Lock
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

from .attribute_verification import (
    ATTRIBUTE_THETA, Siglip, attribute_vote, combined_verdict, foreground_crop,
)
from .query_parser import dimensions, load_aliases, query_vocabulary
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
        vocabulary = self.declare_parameter('query_vocabulary', '').value
        self.query_aliases = load_aliases(vocabulary or None)
        self.attribute_config = self.declare_parameter('attribute_config', '').value
        self.attribute_encoder = None
        self.attribute_preload = None
        self.class_mapping = CLASSES
        self.v2_words = json.loads(Path(vocab_path).read_text()) if verify_policy != 'none' else []
        self.vocab_category = None
        self.v2_lock = Lock()
        self.active_query_id = None
        cache = Path(weights).parent.parent
        self.clip_cache = cache / 'clip'
        params = yaml.safe_load(Path(config).read_text())
        self.odom = 'odom'
        self.base = params['base_frame']
        self.cloud_frame = params['pointcloud_frame']
        self.floor_reference = params['floor_reference_m']
        self.K = np.asarray(params['camera_k']).reshape(3, 3)
        self.T_lidar2cam = np.eye(4)
        self.T_lidar2cam[:3, :3] = Rotation.from_quat(
            params['lidar_to_camera_quaternion']).as_matrix()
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
                self.verifier.set_classes(self.v2_words)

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

        self.active_query_ack = self.create_publisher(String, '/ovn/active_query_ack', 10)
        self.create_subscription(String, '/ovn/active_query', self.active_query, 10)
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
                base_position, _ = transform(
                    self.tf.lookup_transform(self.odom, self.base, cloud_time))
            except TransformException:
                continue
            return stamp, cloud, image, lidar, camera, base_position
        if self.pairs and self.pairs[-1][0] > self.last_stamp:
            self.discards['historical_tf_pending'] += 1

    def active_query(self, message):
        """Inject just the requested base category and restore exact legacy words afterward."""
        query = json.loads(message.data)
        category = query['category']
        query_id = query['query_id']
        if self.active_query_id is not None and query_id < self.active_query_id:
            return
        if self.verifier is not None and self.verification_partition != 'P0':
            self.active_query_ack.publish(String(data=json.dumps(
                dict(query_id=query['query_id'], category=category, ready=False))))
            return
        if query.get('preload_attribute_encoder'):
            self.schedule_attribute_preload(query_id)
        if query.get('preload_only'):
            self.active_query_id = query_id
            return
        self.clear_verification()
        base, expanded, mapping = query_vocabulary(category, self.query_aliases, self.v2_words)
        import clip
        try:
            load_cached = partial(clip.load, download_root=str(self.clip_cache))
            with patch.object(clip, 'load', load_cached):
                self.model.set_classes(base)
                if self.verifier is not None:
                    with self.v2_lock:
                        self.verifier.set_classes(expanded)
        except Exception as exc:
            self.get_logger().error(f'Vocabulary injection failed: {exc}')
            self.active_query_ack.publish(String(data=json.dumps(
                dict(query_id=query['query_id'], category=category, ready=False))))
            return
        self.class_mapping = mapping
        self.vocab_category = category
        self.active_query_id = query_id
        self.active_query_ack.publish(String(data=json.dumps(
            dict(query_id=query['query_id'], category=category, ready=True,
                 v0_words=base, v2_words=expanded, attribute_words_in_v0=False))))

    def verify_request(self, message):
        request = json.loads(message.data)
        query_id = request.get('query_id')
        # Legacy categories can start a newer query without a vocabulary switch.
        if (self.active_query_id is not None and query_id is not None
                and query_id < self.active_query_id):
            return
        if (request['category'] not in CLASSES.values()
                and request['category'] != self.vocab_category):
            return
        self.clear_verification()
        if query_id is not None:
            self.active_query_id = query_id
        self.verification = dict(request=request,
                                 requested_ns=self.get_clock().now().nanoseconds, frames=[])

    def clear_verification(self):
        if self.verification is not None:
            for _, future in self.verification['frames']:
                if future is not None:
                    future.cancel()
            task = self.verification.get('attribute_future')
            if task is not None:
                task.cancel()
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
        self.timing.emit('v2_begin', wall_ns=started, image_ns=stamp,
                         queue_waiting_at_submit=waiting)
        with self.v2_lock:
            result = self.verifier.predict(bgr, device=0, imgsz=640, conf=.25, verbose=False)[0]
        expanded = self.detection_records(result, result.boxes.data.cpu().numpy())
        self.timing.emit('v2', start_wall_ns=started, image_ns=stamp,
                         queue_waiting_at_submit=waiting)
        return expanded

    def capture_verification_frame(self, stamp, bgr, camera, v0, filename, attribute_input=None):
        frames = self.verification['frames']
        request = self.verification['request']
        height, width = bgr.shape[:2]
        projected = projection_box(request['aabb'], *camera, self.K, width, height)
        waiting = sum(future is not None and not (future.running() or future.done())
                      for _, future in frames) if self.timing else None
        future = (self.verify_worker.submit(self.predict_expanded, bgr.copy(), stamp, waiting)
                  if projected is not None else None)
        frame = dict(stamp_ns=stamp, rgb=filename, projected_box=projected, v0=v0)
        if attribute_input is not None:
            frame['_attribute_input'] = attribute_input
        frames.append((frame, future))

    def schedule_attribute_preload(self, query_id):
        """Queue the one model loader on the same worker used for verification."""
        future = self.attribute_preload
        if future is not None and not future.done():
            future.add_done_callback(partial(self.attribute_preload_done, query_id))
            return
        if self.attribute_encoder is not None or self.verify_worker is None:
            self.publish_preload_status(query_id, self.attribute_encoder is not None)
            return
        self.attribute_preload = self.verify_worker.submit(
            self.preload_attribute_encoder, query_id)
        self.attribute_preload.add_done_callback(partial(self.attribute_preload_done, query_id))

    def attribute_preload_done(self, query_id, future):
        if not future.cancelled():
            self.publish_preload_status(query_id, future.result())

    def publish_preload_status(self, query_id, ready):
        self.active_query_ack.publish(String(data=json.dumps(
            dict(query_id=query_id, attribute_preload_done=True, ready=ready))))

    def preload_attribute_encoder(self, query_id):
        """Load SigLIP on the worker and record failure without disturbing the ROS callback."""
        start_sim_ns = self.get_clock().now().nanoseconds
        start = time.perf_counter()
        error = None
        try:
            self.attribute_encoder = Siglip(self.attribute_config)
        except Exception as exc:
            error = str(exc)
            self.get_logger().error(f'SigLIP preload failed: {exc}')
        else:
            self.get_logger().info('Stage 2 local SigLIP FP16 loaded for attribute query')
        self.append_record('attribute_preload.jsonl', dict(
            query_id=query_id, start_sim_ns=start_sim_ns,
            end_sim_ns=self.get_clock().now().nanoseconds,
            encoder_load_ms=(time.perf_counter() - start) * 1000,
            ready=self.attribute_encoder is not None, error=error))
        return self.attribute_encoder is not None

    def score_attributes(self, verified, inputs, request):
        started = time.perf_counter()
        dims = dimensions(request['attribute_query'])
        crops, infos = [], []
        for frame, data in zip(verified, inputs):
            anchor = (frame.get('v0_candidate') or {}).get('box')
            if data is None:
                crop, info = None, dict(crop_source='raw_bbox', points=None, reason='no_input')
            else:
                bgr, xyz, pixels, camera, floor = data
                located = (lift(anchor, pixels, xyz, camera, floor)
                           if anchor is not None and xyz is not None and floor is not None
                           else None)
                crop, info = foreground_crop(bgr, anchor, xyz, pixels, located)
            crops.append(crop)
            infos.append(info)
        preprocess_ms = (time.perf_counter() - started) * 1000
        begin = time.perf_counter()
        if self.attribute_encoder is None:
            scores = [dict.fromkeys(dims) for _ in crops]
        else:
            scores = self.attribute_encoder.score(request['category'], dims, crops)
        self.append_record('attribute_profile.jsonl', dict(
            request_id=request['request_id'], query_id=request.get('query_id'),
            crop_preprocess_ms=preprocess_ms, encoder_load_ms=0.,
            encoder_ready=self.attribute_encoder is not None,
            inference_wall_ms=(time.perf_counter() - begin) * 1000,
            total_wall_ms=(time.perf_counter()-started)*1000,
            valid_crops=sum(crop is not None for crop in crops),
            lidar_crops=sum(info['crop_source'] == 'lidar_fg' for info in infos)))
        for frame, info, values in zip(verified, infos, scores):
            frame['foreground'] = info
            frame['crop_source'] = info['crop_source']
            frame['attribute_votes'] = {dim: attribute_vote(values[dim], target)
                                        for dim, target in dims.items()}
        return verified

    def publish_verification(self, request, verified):
        # Preserve the original response schema for unqualified categories.
        complete = len(verified) == FRAME_COUNT
        verdict = viewpoint_verdict(verified) if complete else 'NO_EVIDENCE'
        response = dict(request, verdict=verdict, frames=verified)
        response.update(s=viewpoint_score(verified) if complete else None,
                        verification_partition=self.verification_partition,
                        theta=THETA)
        if request.get('attribute_query'):
            response.update(combined_verdict(verified, request['attribute_query']),
                            attribute_theta=ATTRIBUTE_THETA, foreground_style='tight',
                            obs_gate=False)
        self.append_record('verify.jsonl', response)
        self.verify_results.publish(String(data=json.dumps(response, ensure_ascii=False)))
        self.verification = None

    def poll_verification(self):
        pending = self.verification
        if pending is None:
            return
        if self.get_clock().now().nanoseconds - pending['requested_ns'] >= WAIT_SIM_SEC * 1e9:
            self.clear_verification()
            return
        frames = pending['frames']
        task = pending.get('attribute_future')
        if task is not None:
            if task.done():
                # A model/cache/inference error is not a valid attribute rejection or success.
                try:
                    verified = task.result()
                except Exception as exc:
                    self.get_logger().error(f'SigLIP attribute inference failed: {exc}')
                    verified = pending['verified']
                    for frame in verified:
                        frame.update(attribute_votes={}, crop_source='not_evaluated',
                                     foreground=dict(reason='attribute_inference_error'))
                self.publish_verification(pending['request'], verified)
            return
        if len(frames) == FRAME_COUNT and all(
                future is None or future.done() for _, future in frames):
            request = pending['request']
            verified, inputs = [], []
            for frame, future in frames:
                try:
                    expanded = future.result() if future is not None else []
                except Exception as exc:
                    self.get_logger().error(f'V2 verification inference failed: {exc}')
                    expanded = []
                inputs.append(frame.pop('_attribute_input', None))
                extra = (dict(class_mapping=self.class_mapping)
                         if request['category'] not in CLASSES.values() else {})
                decision = verify_frame(
                    request['category'], frame['projected_box'], frame.pop('v0'), expanded,
                    verification_partition=self.verification_partition,
                    partition_table=self.partition_table, **extra)
                verified.append(dict(frame, v2_detections=expanded, **decision))
            if request.get('attribute_query') and viewpoint_verdict(verified) == 'ACCEPT':
                pending['verified'] = verified
                pending['attribute_future'] = self.verify_worker.submit(
                    self.score_attributes, verified, inputs, request)
                return
            if request.get('attribute_query'):
                for frame in verified:
                    frame.update(attribute_votes={}, crop_source='not_evaluated',
                                 foreground=dict(reason='category_gate_not_accepted'))
            # Call via class for the original SimpleNamespace regression tests.
            Detector.publish_verification(self, request, verified)

    def geometry(self, cloud, lidar, camera, base_position, shape):
        lidar_position, lidar_rotation = lidar
        camera_position, _ = camera
        points = parse_livox_points(cloud)
        mask, u, v = project_points_pinhole(points, self.T_lidar2cam, self.K, *shape)
        xyz = lidar_rotation.apply(points) + lidar_position
        if self.floor_reference > 0:
            floor = base_position[2] - self.floor_reference
        elif len(xyz):
            near = np.linalg.norm(xyz[:, :2] - base_position[:2], axis=1) < 2.
            floor = np.percentile(xyz[near, 2] if near.any() else xyz[:, 2], 5)
        else:
            floor = None
        pixels = np.column_stack((u[mask], v[mask]))
        return xyz[mask], pixels, camera_position, floor

    def process(self):
        self.poll_verification()
        collecting = (self.verification is not None
                      and len(self.verification['frames']) < FRAME_COUNT)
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
        geometry = None
        attribute_input = None
        if collecting and self.verification['request'].get('attribute_query'):
            geometry = self.geometry(cloud, lidar, camera, base_position, bgr.shape[:2])
            attribute_input = (bgr.copy(), *geometry)
        if self.records is not None or collecting:
            v0 = self.detection_records(boxes, detected)
            filename = self.record_frame(stamp, bgr, v0, inference_ms)
            if collecting:
                self.capture_verification_frame(stamp, bgr, camera, v0, filename, attribute_input)
        self.processed += 1
        now = self.get_clock().now().nanoseconds / 1e9
        if self.started is None:
            self.started = now
        if geometry is None:
            geometry = self.geometry(cloud, lidar, camera, base_position, bgr.shape[:2])
        xyz, pixels, camera_position, floor = geometry
        if floor is None:
            return
        result = []
        for *box, score, index in detected:
            group = self.class_mapping.get(boxes.names[int(index)])
            if group is None:
                continue
            data = lift(box, pixels, xyz, camera_position, floor)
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

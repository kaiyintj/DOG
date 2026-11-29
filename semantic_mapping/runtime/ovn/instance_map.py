"""Associate detections and count independent observing poses."""

import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def iou3d(a, b):
    lo, hi = np.asarray(a)
    other_lo, other_hi = np.asarray(b)
    intersection = np.maximum(0, np.minimum(hi, other_hi) - np.maximum(lo, other_lo)).prod()
    union = np.prod(hi - lo) + np.prod(other_hi - other_lo) - intersection
    return intersection / union if union > 0 else 0.


def update(instances, observation, mode):
    category = observation['category']
    center = np.asarray(observation['centroid'])
    candidates = []
    for item in instances:
        if item['category'] != category:
            continue
        distance = np.linalg.norm(center[:2] - np.asarray(item['centroid'][:2]))
        if distance < .6 or iou3d(item['aabb'], observation['aabb']) > .1:
            candidates.append((distance, item))
    if candidates:
        item = min(candidates, key=lambda pair: pair[0])[1]
    else:
        item = dict(id=len(instances) + 1, category=category, centroid=observation['centroid'],
                    aabb=observation['aabb'], n_frames=0, n_views=0, score_sum=0.,
                    total_points=0, views=[], last_seen=-1, frame_score=0.)
        instances.append(item)
    points = observation['points']
    weight = points / (points + item['total_points'])
    for field in ('centroid', 'aabb'):
        item[field] = ((1 - weight) * np.asarray(item[field]) +
                       weight * np.asarray(observation[field])).tolist()
    item['total_points'] += points

    score = min(observation['score'], 1.)
    stamp = observation['stamp_ns']
    if stamp != item['last_seen']:
        item['n_frames'] += 1
        item['score_sum'] += score
        item['frame_score'] = score
        item['last_seen'] = stamp
    elif score > item['frame_score']:
        item['score_sum'] += score - item['frame_score']
        item['frame_score'] = score

    position = observation['camera_position']
    orient = np.asarray(observation['camera_orientation'])
    for view in item['views']:
        dot = abs(float(orient @ np.asarray(view['orientation'])))
        if math.dist(position, view['position']) < .3 and dot > math.cos(math.radians(15) / 2):
            view['score'] = max(view['score'], score)
            break
    else:
        item['views'].append(dict(position=position, orientation=orient.tolist(), score=score))
    item['n_views'] = len(item['views'])
    if mode == 'frames':
        item['evidence'] = item['score_sum']
        item['publishable'] = item['n_frames'] >= 3 and item['score_sum'] / item['n_frames'] >= .3
    else:
        item['evidence'] = sum(view['score'] for view in item['views'])
        item['publishable'] = item['n_views'] >= 2 and item['evidence'] >= 1.
    return item


class InstanceMap(Node):
    def __init__(self):
        super().__init__('ovn_instance_map_node')
        self.mode = self.declare_parameter('evidence_mode', 'bounded_views').value
        self.frame = self.declare_parameter('frame', 'odom').value
        self.instances = []
        self.output = self.create_publisher(String, '/ovn/instances', 10)
        self.markers = self.create_publisher(MarkerArray, '/ovn/markers', 10)
        self.create_subscription(String, '/ovn/observations', self.observe, 10)

    def observe(self, message):
        for observation in json.loads(message.data):
            update(self.instances, observation, self.mode)
        instances = [{key: value for key, value in item.items()
                      if key not in ('views', 'frame_score', 'total_points')}
                     for item in self.instances]
        self.output.publish(String(data=json.dumps(instances)))
        markers = MarkerArray()
        for item in instances:
            marker = Marker()
            marker.header.frame_id = self.frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id = 'ovn_instances', item['id']
            marker.type, marker.action = Marker.CUBE, Marker.ADD
            lo, hi = np.asarray(item['aabb'])
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = ((lo + hi) / 2).tolist()
            marker.pose.orientation.w = 1.
            marker.scale.x, marker.scale.y, marker.scale.z = np.maximum(hi - lo, .03).tolist()
            marker.color.a = .7 if item['publishable'] else .3
            if item['category'] == 'chair':
                marker.color.g, marker.color.b = .7, 1.
            else:
                marker.color.r, marker.color.g = 1., .65
            markers.markers.append(marker)
        self.markers.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = InstanceMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

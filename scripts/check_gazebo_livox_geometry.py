#!/usr/bin/env python3
"""Exercise the actual Livox plugin and RGB projection in a stationary Gazebo world.

Each test lane has its own static sensor and known plane. Nothing drives a robot.
The nine red visual markers have no collision: they independently locate the
expected LiDAR endpoints in the rendered camera image. No range compensation is
applied. Launch in a sourced ROS workspace; an X display is required for cameras.
"""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from PIL import Image, ImageDraw
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
import yaml

from semantic_mapping.runtime.semantic_projection import project_points_pinhole


CASES = (
    ('distance_1m', 1.0, True),
    ('distance_2m', 2.0, True),
    ('distance_4m', 4.0, True),
    ('below_min', 0.05, False),
    ('above_min', 0.11, False),
    ('below_max', 4.99, False),
    ('at_max', 5.0, False),
    ('beyond_max', 5.1, False),
    ('empty', None, False),
    ('at_min', 0.1, False),
)
MIN_RANGE, MAX_RANGE = 0.1, 5.0


def camera_transform(config):
    params = yaml.safe_load(Path(config).read_text())['ga_bsvm_node']['ros__parameters']
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(params['lidar_to_camera_quaternion']).as_matrix()
    transform[:3, 3] = params['lidar_to_camera_translation']
    return transform


def marker_points(distance):
    # Unequal, off-centre spacing prevents a mirrored/180-degree wrong rotation
    # from passing an unordered centroid match against a symmetric target.
    return np.array([[distance, y, z] for z in (-0.18, 0.01, 0.24)
                     for y in (-0.27, 0.03, 0.25)])


def read_cloud(message):
    fields = {field.name: field for field in message.fields}
    endian = '>' if message.is_bigendian else '<'
    dtype = np.dtype({'names': ['x', 'y', 'z'],
                      'formats': [endian + 'f4'] * 3,
                      'offsets': [fields[name].offset for name in ('x', 'y', 'z')],
                      'itemsize': message.point_step})
    rows = np.frombuffer(message.data, np.uint8).reshape(message.height, message.row_step)
    packed = rows[:, :message.width * message.point_step].copy()
    points = packed.reshape(-1).view(dtype).reshape(-1)
    return np.column_stack([points[name] for name in ('x', 'y', 'z')])


def read_rgb(message):
    if message.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unsupported camera encoding: {message.encoding}')
    raw = np.frombuffer(message.data, np.uint8).reshape(message.height, message.step)
    rgb = raw[:, :message.width * 3].reshape(message.height, message.width, 3).copy()
    return rgb if message.encoding == 'rgb8' else rgb[:, :, ::-1].copy()


def projection_metrics(points, rgb, camera_info, transform):
    matrix = np.asarray(camera_info.k).reshape(3, 3)
    valid, pixel_u, pixel_v = project_points_pinhole(
        points, transform, matrix, rgb.shape[0], rgb.shape[1],
        camera_info.width, camera_info.height)
    projected = np.column_stack([pixel_u[valid], pixel_v[valid]])
    red = ((rgb[:, :, 0] > 180) & (rgb[:, :, 1] < 80)
           & (rgb[:, :, 2] < 80)).astype(np.uint8)
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(red)
    del labels, count
    markers = centroids[1:][stats[1:, cv2.CC_STAT_AREA] >= 4]
    if len(projected) != 9 or len(markers) != 9:
        return {'passed': False, 'projected_points': len(projected),
                'detected_markers': len(markers)}, projected, markers
    distances = np.linalg.norm(projected[:, None, :] - markers[None, :, :], axis=2)
    row, col = linear_sum_assignment(distances)
    errors = distances[row, col]
    return {'passed': bool(np.max(errors) <= 1.5), 'projected_points': 9,
            'detected_markers': 9, 'median_error_px': float(np.median(errors)),
            'p95_error_px': float(np.percentile(errors, 95)),
            'max_error_px': float(errors.max())}, projected, markers


def plane_metrics(points, distance):
    norms = np.linalg.norm(points, axis=1)
    finite = np.all(np.isfinite(points), axis=1)
    valid = finite & (norms > 1e-6)
    expected_hit = distance is not None and MIN_RANGE < distance < MAX_RANGE
    if not expected_hit:
        return {'passed': bool(finite.all() and len(points) == 9
                               and np.count_nonzero(valid) == 0),
                'expected_hit': False, 'nonzero_points': int(valid.sum()),
                'total_points': len(points)}
    residual = points[valid, 0] - distance
    passed = finite.all() and len(points) == 9 and len(residual) == 9
    passed = passed and abs(np.median(residual)) <= .01
    passed = passed and np.percentile(np.abs(residual), 95) <= .02
    return {'passed': bool(passed), 'expected_hit': True,
            'nonzero_points': int(valid.sum()), 'total_points': len(points),
            'signed_median_error_m': float(np.median(residual)) if len(residual) else None,
            'p95_absolute_error_m': float(np.percentile(np.abs(residual), 95))
            if len(residual) else None}


def write_world(output, plugin_directory):
    """Build collision planes and independent rendered markers, with no downloads."""
    sdf = ET.Element('sdf', version='1.6')
    world = ET.SubElement(sdf, 'world', name='livox_geometry')
    ET.SubElement(world, 'gravity').text = '0 0 0'
    physics = ET.SubElement(world, 'physics', name='ode', type='ode')
    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_update_rate').text = '1000'
    scene = ET.SubElement(world, 'scene')
    ET.SubElement(scene, 'ambient').text = '1 1 1 1'
    ET.SubElement(scene, 'background').text = '.1 .1 .1 1'
    ET.SubElement(scene, 'shadows').text = 'false'
    for index, (name, distance, camera) in enumerate(CASES):
        lane_y = index * 10
        model = ET.SubElement(world, 'model', name=name)
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'0 {lane_y} 1 0 0 0'
        link = ET.SubElement(model, 'link', name='mid360_link')
        sensor = ET.SubElement(link, 'sensor', name='livox', type='ray')
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '10'
        filename = str(Path(plugin_directory) / 'libros2_livox.so')
        plugin = ET.SubElement(sensor, 'plugin', name=f'{name}_livox', filename=filename)
        ros = ET.SubElement(plugin, 'ros')
        ET.SubElement(ros, 'namespace').text = f'/geometry/{name}'
        ET.SubElement(ros, 'argument').text = '--ros-args'
        ET.SubElement(ros, 'argument').text = '-p'
        ET.SubElement(ros, 'argument').text = 'use_sim_time:=true'
        ray = ET.SubElement(plugin, 'ray')
        scan = ET.SubElement(ray, 'scan')
        for axis in ('horizontal', 'vertical'):
            elem = ET.SubElement(scan, axis)
            for key, value in [('samples', '2'), ('resolution', '1'),
                               ('min_angle', '-.1'), ('max_angle', '.1')]:
                ET.SubElement(elem, key).text = value
        limits = ET.SubElement(ray, 'range')
        for key, value in [('min', str(MIN_RANGE)), ('max', str(MAX_RANGE)),
                           ('resolution', '.002')]:
            ET.SubElement(limits, key).text = value
        # Boundary tests use nine straight rays; planar checks also exercise angles.
        targets = marker_points(distance) if camera else np.tile([1., 0., 0.], (9, 1))
        csv_file = output / f'{name}_scan.csv'
        csv_lines = ['time,azimuth,zenith']
        for j, point in enumerate(targets):
            azimuth = np.degrees(np.arctan2(point[1], point[0]))
            zenith = 90 - np.degrees(np.arctan2(point[2], np.hypot(point[0], point[1])))
            csv_lines.append(f'{j * .001},{azimuth},{zenith}')
        csv_file.write_text('\n'.join(csv_lines) + '\n')
        for key, value in [('samples', '9'), ('downsample', '1'),
                           ('csv_file_name', str(csv_file)), ('topic', f'/geometry/{name}/lidar'),
                           ('frame_name', f'{name}_lidar')]:
            ET.SubElement(plugin, key).text = value
        if camera:
            cam = ET.SubElement(link, 'sensor', name='d435i', type='camera')
            ET.SubElement(cam, 'pose').text = '.2 0 .06 0 0 0'
            ET.SubElement(cam, 'always_on').text = 'true'
            ET.SubElement(cam, 'update_rate').text = '5'
            camera_elem = ET.SubElement(cam, 'camera')
            ET.SubElement(camera_elem, 'horizontal_fov').text = '1.2217'
            image = ET.SubElement(camera_elem, 'image')
            for key, value in [('width', '640'), ('height', '480'), ('format', 'R8G8B8')]:
                ET.SubElement(image, key).text = value
            clip = ET.SubElement(camera_elem, 'clip')
            ET.SubElement(clip, 'near').text = '.02'
            ET.SubElement(clip, 'far').text = '20'
            cp = ET.SubElement(cam, 'plugin', name=f'{name}_camera',
                               filename='libgazebo_ros_camera.so')
            cr = ET.SubElement(cp, 'ros')
            ET.SubElement(cr, 'namespace').text = f'/geometry/{name}'
            ET.SubElement(cp, 'camera_name').text = 'd435i'
            ET.SubElement(cp, 'frame_name').text = f'{name}_optical'
        if distance is None:
            continue
        wall = ET.SubElement(world, 'model', name=f'{name}_plane')
        ET.SubElement(wall, 'static').text = 'true'
        ET.SubElement(wall, 'pose').text = f'{distance + .005} {lane_y} 1 0 0 0'
        wl = ET.SubElement(wall, 'link', name='plane')
        for kind in ('collision', 'visual'):
            elem = ET.SubElement(wl, kind, name=kind)
            box = ET.SubElement(ET.SubElement(elem, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = '.01 4 4'
            if kind == 'visual':
                material = ET.SubElement(elem, 'material')
                ET.SubElement(material, 'ambient').text = '.5 .5 .5 1'
                ET.SubElement(material, 'diffuse').text = '.5 .5 .5 1'
                ET.SubElement(material, 'emissive').text = '.5 .5 .5 1'
        if camera:
            for j, point in enumerate(targets):
                visual = ET.SubElement(wl, 'visual', name=f'red_marker_{j}')
                ET.SubElement(visual, 'pose').text = f'-.0052 {point[1]} {point[2]} 0 0 0'
                geom = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
                ET.SubElement(geom, 'size').text = '.0002 .08 .08'
                material = ET.SubElement(visual, 'material')
                for channel in ('ambient', 'diffuse', 'emissive'):
                    ET.SubElement(material, channel).text = '1 0 0 1'
                ET.SubElement(visual, 'cast_shadows').text = 'false'
    world_path = output / 'geometry.world'
    ET.ElementTree(sdf).write(world_path, encoding='unicode', xml_declaration=True)
    return world_path


def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, CameraInfo, Image as ImageMessage

    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        raise ValueError(f'Refusing nonempty output: {output}')
    output.mkdir(parents=True, exist_ok=True)
    world_path = write_world(output, args.plugin_directory.resolve())
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.domain)
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['GAZEBO_MASTER_URI'] = f'http://127.0.0.1:{args.port}'
    env['GAZEBO_MODEL_DATABASE_URI'] = ''
    env['ROS_LOG_DIR'] = str(output / 'ros_logs')
    env['GAZEBO_LOG_PATH'] = str(output / 'gazebo_logs')
    env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    # Keep DDS discovery, server logs and GUI rendering scoped to this run.
    os.environ.update({key: env[key] for key in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY',
                                               'ROS_LOG_DIR')})
    received = {name: {'clouds': []} for name, _, _ in CASES}
    rclpy.init()
    node = rclpy.create_node('livox_geometry_acceptance')
    subscriptions = []
    for name, _, camera in CASES:
        def cloud_cb(message, key=name):
            if len(received[key]['clouds']) < 10:
                received[key]['clouds'].append(read_cloud(message))
        subscriptions.append(node.create_subscription(
            PointCloud2, f'/geometry/{name}/lidar_PointCloud2', cloud_cb,
            qos_profile_sensor_data))
        if camera:
            def image_cb(message, key=name):
                received[key]['image'] = message
            def info_cb(message, key=name):
                received[key]['info'] = message
            subscriptions.append(node.create_subscription(
                ImageMessage, f'/geometry/{name}/d435i/image_raw', image_cb,
                qos_profile_sensor_data))
            subscriptions.append(node.create_subscription(
                CameraInfo, f'/geometry/{name}/d435i/camera_info', info_cb,
                qos_profile_sensor_data))
    process = None
    try:
        with (output / 'gzserver.log').open('w') as log:
            process = subprocess.Popen(
                ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so', str(world_path)],
                stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            deadline = time.monotonic() + args.timeout
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                complete = all(len(received[name]['clouds']) >= 10 and
                               (not camera or 'info' in received[name]
                                and 'image' in received[name])
                               for name, _, camera in CASES)
                if complete or process.poll() is not None:
                    break
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
    transform = camera_transform(args.mapper_config)
    result = {'scope': 'stationary known planes with actual Livox and RGB camera plugins; '
              'not SLAM, moving scans, segmentation or navigation acceptance',
              'plugin': str(args.plugin_directory.resolve() / 'libros2_livox.so'),
              'range_compensation_m': 0., 'min_range_m': MIN_RANGE,
              'max_range_m': MAX_RANGE, 'scans_required': 10,
              'camera_transform': transform.tolist(), 'cases': {}}
    for name, distance, camera in CASES:
        data = received[name]
        if len(data['clouds']) < 10:
            result['cases'][name] = {'passed': False, 'scans': len(data['clouds']),
                                     'reason': 'insufficient actual point clouds'}
            continue
        cloud = data['clouds'][-1]
        np.savez_compressed(output / f'{name}_points.npz', points=cloud,
                            all_scans=np.stack(data['clouds']))
        per_scan = [plane_metrics(points, distance) for points in data['clouds']]
        metrics = {'scans': len(data['clouds']), 'plane': plane_metrics(cloud, distance),
                   'all_scan_plane_passed': all(item['passed'] for item in per_scan)}
        if camera:
            if 'image' not in data or 'info' not in data:
                metrics['projection'] = {'passed': False, 'reason': 'missing actual RGB/info'}
            else:
                rgb = read_rgb(data['image'])
                Image.fromarray(rgb).save(output / f'{name}_rgb.png')
                info = data['info']
                projection, pixels, centers = projection_metrics(cloud, rgb, info, transform)
                metrics['projection'] = projection
                (output / f'{name}_camera_info.json').write_text(json.dumps(
                    {'width': info.width, 'height': info.height, 'k': list(info.k),
                     'frame': info.header.frame_id}, indent=2) + '\n')
                canvas = Image.fromarray(rgb)
                draw = ImageDraw.Draw(canvas)
                for u, v in pixels:
                    draw.line((u-4, v, u+4, v), fill='lime', width=1)
                    draw.line((u, v-4, u, v+4), fill='lime', width=1)
                for u, v in centers:
                    draw.ellipse((u-5, v-5, u+5, v+5), outline='cyan', width=1)
                canvas.save(output / f'{name}_projection.png')
                short = cloud * (1 - .1 / np.linalg.norm(cloud, axis=1))[:, None]
                metrics['minus_0p1m_sensitivity_control'] = projection_metrics(
                    short, rgb, info, transform)[0]
                rotated = transform.copy()
                rotated[:3, :3] = np.diag([-1., -1., 1.]) @ transform[:3, :3]
                metrics['rotated_180deg_sensitivity_control'] = projection_metrics(
                    cloud, rgb, info, rotated)[0]
                metrics['wrong_rotation_rejected'] = not metrics[
                    'rotated_180deg_sensitivity_control']['passed']
        metrics['passed'] = (metrics['all_scan_plane_passed'] and
                             metrics.get('projection', {'passed': True})['passed'] and
                             metrics.get('wrong_rotation_rejected', True))
        result['cases'][name] = metrics
    result['passed'] = all(item['passed'] for item in result['cases'].values())
    (output / 'geometry_summary.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result['passed'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plugin-directory', type=Path, default=Path(
        '/home/yk/ws/install/ros2_livox_simulation/lib'))
    parser.add_argument('--mapper-config', type=Path, default=Path(__file__).resolve().parents[1]
                        / 'config/semantic_mapping_sim_indoor.yaml')
    parser.add_argument('--domain', type=int, default=217)
    parser.add_argument('--port', type=int, default=11358)
    parser.add_argument('--timeout', type=float, default=60.)
    args = parser.parse_args()
    raise SystemExit(run(args))


if __name__ == '__main__':
    main()

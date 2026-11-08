"""One Small House capture and matched offline comparison; no hardware or Nav2.

Ground truth controls the experimental observation poses only. The mapping chain
still uses FAST-LIO. Existing offline code constructs partial geometric labels.
"""

import argparse
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time
import select

import yaml

REPO = Path(__file__).resolve().parents[1]
WS = REPO.parents[1]
sys.path.insert(0, str(REPO))
DEFAULT_PILOT = WS / 'indoor_benchmark_runs/aws_small_house/20261024_视角预试验'
PHASES = ('clear_1', 'transition_to_oblique', 'oblique',
          'transition_to_clear', 'clear_2', 'end')
TOPICS = ('/clock', '/tf', '/tf_static', '/robot_description',
          '/d435i/image_raw', '/d435i/camera_info', '/livox/lidar',
          '/livox/lidar_PointCloud2', '/imu/data', '/Odometry',
          '/odom/ground_truth', '/segformer/source_image',
          '/segformer/project_posterior', '/segformer/color_mask',
          '/segformer/semantic_capability', '/cmd_vel_champ', '/fusion_test/phase')
POSITION_TOLERANCE = .07
YAW_TOLERANCE = .08


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_values(pose):
    p, q = pose['position'], pose['orientation']
    yaw = math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']),
                     1 - 2 * (q['y'] ** 2 + q['z'] ** 2))
    return (float(p['x']), float(p['y']), yaw)


def load_pose(path):
    data = next(x for x in yaml.safe_load_all(path.read_text()) if x)
    if data['header']['frame_id'] != 'world' or data['child_frame_id'] != 'base_link':
        raise ValueError('Saved poses must describe world -> base_link')
    result = pose_values(data['pose']['pose'])
    if not all(math.isfinite(x) for x in result):
        raise ValueError('Non-finite saved pose')
    return result


def reference_pose(pose, backoff):
    """Freeze a farther reference view before capture; never select by outcome."""
    if not math.isfinite(backoff) or not 0. <= backoff <= 1.:
        raise ValueError('Reference backoff must be between 0 and 1 metre')
    return (pose[0] - backoff * math.cos(pose[2]),
            pose[1] - backoff * math.sin(pose[2]), pose[2])


def at_target(pose, target):
    return (math.hypot(target[0] - pose[0], target[1] - pose[1]) <= POSITION_TOLERANCE
            and abs(wrap(target[2] - pose[2])) <= YAW_TOLERANCE)


def velocity_to(pose, target):
    """Low-speed planar feedback, including CHAMP's supported lateral velocity."""
    if at_target(pose, target):
        return (0., 0., 0.)
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = math.hypot(dx, dy)
    factor = min(.6, .12 / max(distance, 1e-9)) if distance > POSITION_TOLERANCE else 0.
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (factor * (c * dx + s * dy), factor * (-s * dx + c * dy),
            max(-.25, min(.25, .8 * wrap(target[2] - pose[2]))))


def check_phases(rows, transition_limit=60.):
    if [r['phase'] for r in rows] != list(PHASES):
        raise ValueError('Recorded phase sequence is missing, repeated or aborted')
    durations = {a['phase']: b['sim_sec'] - a['sim_sec'] for a, b in zip(rows, rows[1:])}
    if any(x <= 0 for x in durations.values()):
        raise ValueError('Recorded phase time did not increase')
    for name, expected in [('clear_1', 30), ('oblique', 20), ('clear_2', 90)]:
        if abs(durations[name] - expected) > 1.:
            raise ValueError(f'{name} duration {durations[name]:.3f}s differs from {expected}s')
    for name in ('transition_to_oblique', 'transition_to_clear'):
        if durations[name] > transition_limit:
            raise ValueError(f'{name} exceeded {transition_limit:g} simulation seconds')
    return durations


def check_capture(run, transition_limit=60.):
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String

    metadata = yaml.safe_load((run / 'sensors/metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {x['topic_metadata']['name']: x['message_count'] for x in metadata['topics_with_message_count']}
    missing = [x for x in TOPICS if not counts.get(x)]
    if missing:
        raise ValueError(f'Recorded topics are empty: {missing}')
    # Existing reference loader reads this specific unsplit SQLite bag.
    bags = sorted((run / 'sensors').glob('*.db3'))
    if [p.name for p in bags] != ['sensors_0.db3']:
        raise ValueError('Existing evaluator requires one sensors_0.db3 file')
    with sqlite3.connect(bags[0].as_uri() + '?mode=ro', uri=True) as db:
        tid = db.execute('SELECT id FROM topics WHERE name=?', ('/fusion_test/phase',)).fetchone()[0]
        rows = [{'phase': deserialize_message(data, String).data, 'sim_sec': stamp / 1e9}
                for stamp, data in db.execute(
                    'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp', (tid,))]
    durations = check_phases(rows, transition_limit)
    events = [json.loads(x) for x in (run / 'fusion_trace/events.jsonl').read_text().splitlines()]
    phase_sources = {}
    for left, right in zip(rows, rows[1:]):
        sources = {tuple(e['source_id']) for e in events if e['event'] == 'observation'
                   and left['sim_sec'] <= e['processed_sim_sec'] < right['sim_sec']}
        phase_sources[left['phase']] = len(sources)
    if any(phase_sources[p] == 0 for p in ('clear_1', 'oblique', 'clear_2')):
        raise ValueError('An observation phase has no actual fusion inputs')
    write_json(run / 'config/phases_recorded.json', rows)
    result = {'passed': True, 'durations_sim_sec': durations,
              'distinct_sources_by_phase': phase_sources,
              'scope': 'Recorded phase timing, topic presence and fusion coverage; not efficacy'}
    write_json(run / 'capture_check.json', result)
    return result


def operator_entered():
    """Poll the capture terminal while leaving ROS callbacks and keyboard control live."""
    if not select.select([sys.stdin], [], [], 0)[0]:
        return False
    text = sys.stdin.readline()
    if text == '':
        raise RuntimeError('Capture terminal input closed; recording was not completed')
    if text.strip().lower() == 'q':
        raise KeyboardInterrupt()
    if text.strip():
        print('到位并按 k 停车后，直接按回车；输入 q 回车可中止。', flush=True)
        return False
    return True


def choose_manual_pose(node, prompt, limit_sim):
    print('\n'+prompt, flush=True)
    print(f'本次手动选择最多 {limit_sim:g} 仿真秒；计时观察期间请勿操作方向键。', flush=True)
    start, wall_start = node.sim, time.monotonic()
    selected = None
    while True:
        node.tick()
        if node.sim-start > limit_sim or time.monotonic()-wall_start > max(600, limit_sim*10):
            raise RuntimeError('Manual view selection exceeded the fixed budget')
        if selected is None:
            # Keyboard owns motion until the operator requests a stationary hold.
            if not operator_entered():
                continue
            node.stop_motion()
            selected = tuple(node.pose)
            print('已请求开始，等待实际位姿连续停稳2秒……', flush=True)
        node.send()
        if node.settled(selected):
            return tuple(node.pose)


def manual_sequence(node, run, transition_limit=180.):
    """Operator picks views; timers and actual recorded phase boundaries stay automatic."""
    views = {}
    def choose(name, prompt, limit):
        pose = node.choose_pose(prompt, limit)
        views[name] = {'sim_sec': node.sim, 'world_xy_yaw': pose}
        write_json(run / 'config/manual_views.json', views)
        return pose
    p0 = choose('clear_1',
        '请在终端2手动找参考视角：同一把厨房椅子、同一侧椅背清晰可见。按 k 停车，回到本终端按回车开始30秒。',
        600.)
    node.hold('clear_1', p0, 30)
    node.mark('transition_to_oblique')
    p1 = choose('oblique',
        '现在可移动：保持同一目标，找同一块椅背仍可见但分割发生误判的视角。按 k 停车，回车开始20秒。',
        transition_limit - 1.)
    node.hold('oblique', p1, 20)
    node.mark('transition_to_clear')
    p2 = choose('clear_2',
        '现在可移动：重新看清刚才误判的同一块表面，并检查它在分割图中持续被识别为 chair。按 k 停车，回车开始90秒。',
        transition_limit - 1.)
    node.hold('clear_2', p2, 90)


def controller(run):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    class Capture(Node):
        def __init__(self):
            super().__init__('quality_comparison_capture')
            self.sim = None
            self.pose = None
            self.last_wall = {}
            self.last_stamp = {}
            self.problem = None
            self.samples = deque()
            self.children = []
            self.markers = []
            self.manual_views = False
            self.command = self.create_publisher(Twist, '/cmd_vel_champ', 10)
            self.phase = self.create_publisher(String, '/fusion_test/phase', 10)
            self.create_subscription(Clock, '/clock', self.clock, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom/ground_truth', self.truth, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/Odometry', lambda m: self.seen('lio', m), qos_profile_sensor_data)
            self.create_subscription(Image, '/segformer/project_posterior', lambda m: self.seen('posterior', m), qos_profile_sensor_data)

        def seen(self, name, message):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            if self.last_stamp.get(name) != stamp:
                self.last_wall[name] = time.monotonic()
                self.last_stamp[name] = stamp

        def clock(self, message):
            stamp = message.clock.sec + message.clock.nanosec / 1e9
            if self.sim is not None and stamp < self.sim:
                self.problem = 'Simulation clock moved backwards'
            if stamp != self.sim:
                self.last_wall['clock'] = time.monotonic()
            self.sim = stamp

        def truth(self, message):
            if message.header.frame_id != 'world' or message.child_frame_id != 'base_link':
                self.problem = 'Unexpected ground-truth frame'
                return
            self.seen('truth', message)
            p, q = message.pose.pose.position, message.pose.pose.orientation
            self.pose = pose_values({'position': {'x': p.x, 'y': p.y},
                                    'orientation': {'x': q.x, 'y': q.y, 'z': q.z, 'w': q.w}})
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x*q.x + q.y*q.y))
            pitch = math.asin(max(-1., min(1., 2 * (q.w*q.y - q.z*q.x))))
            self.tilted = max(abs(roll), abs(pitch)) > .5
            stamp = self.last_stamp['truth']
            if not self.samples or stamp > self.samples[-1][0]:
                self.samples.append((stamp, self.pose))
            while self.samples and stamp - self.samples[0][0] > 3.:
                self.samples.popleft()

        def send(self, velocity=(0., 0., 0.)):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = velocity
            self.command.publish(msg)

        def tick(self, ready=True):
            rclpy.spin_once(self, timeout_sec=.01)
            if self.problem:
                raise RuntimeError(self.problem)
            if any(p.poll() is not None for p in self.children):
                raise RuntimeError('Simulator or recorder exited; inspect logs')
            if ready:
                now = time.monotonic()
                if any(now - self.last_wall.get(n, 0) > limit for n, limit in
                       [('clock', 5), ('truth', 5), ('lio', 10), ('posterior', 30)]):
                    raise RuntimeError('Clock, pose, localization or posterior stopped updating')
                if self.tilted:
                    raise RuntimeError('Robot exceeded the 0.5 rad roll/pitch limit')
                limit = 2 if self.manual_views else 1
                if self.count_publishers('/cmd_vel_champ') > limit:
                    raise RuntimeError('Another velocity publisher is active; close keyboard control')
            time.sleep(.04)

        def mark(self, name):
            if self.phase.get_subscription_count() < 1:
                raise RuntimeError('Phase recorder is not connected')
            self.phase.publish(String(data=name))
            self.markers.append({'phase': name, 'sim_sec': self.sim, 'actual_pose': self.pose})
            write_json(run / 'phase_commands.json', self.markers)
            print(f'[{self.sim:.2f} 仿真秒] {name}', flush=True)

        def wait_ready(self):
            deadline = time.monotonic() + 240
            while time.monotonic() < deadline:
                self.tick(ready=False)
                self.send()
                fresh = all(time.monotonic() - self.last_wall.get(n, 0) < 5
                            for n in ('clock', 'truth', 'lio', 'posterior'))
                trace = run / 'fusion_trace/events.jsonl'
                if fresh and not self.tilted and self.phase.get_subscription_count() and trace.exists():
                    if any('"observation"' in x for x in trace.read_text().splitlines()):
                        return
            raise RuntimeError('Startup exceeded 240 wall seconds')

        def settled(self, target):
            if len(self.samples) < 2 or self.samples[-1][0] - self.samples[0][0] < 2.:
                return False
            recent = [p for stamp, p in self.samples if stamp >= self.samples[-1][0] - 2.]
            return (all(at_target(p, target) for p in recent)
                    and max(math.hypot(p[0]-recent[0][0], p[1]-recent[0][1]) for p in recent) < .025
                    and max(abs(wrap(p[2]-recent[0][2])) for p in recent) < .04)

        def move(self, target):
            start, wall_start = self.sim, time.monotonic()
            while True:
                self.tick()
                if self.sim - start > 59. or time.monotonic() - wall_start > 600:
                    raise RuntimeError('Pose transition could not finish within the fixed budget')
                self.send(velocity_to(self.pose, target))
                if self.settled(target):
                    self.send()
                    return

        def choose_pose(self, prompt, limit_sim):
            return choose_manual_pose(self, prompt, limit_sim)

        def hold(self, name, target, duration):
            self.mark(name)
            start, wall_start, reported = self.sim, time.monotonic(), -1
            while self.sim - start < duration:
                self.tick()
                self.send()
                if not at_target(self.pose, target):
                    raise RuntimeError(f'{name}: robot drifted outside the frozen pose tolerance')
                if time.monotonic() - wall_start > max(300, duration * 10):
                    raise RuntimeError('Observation exceeded the wall-time limit')
                elapsed = int((self.sim - start) // 10)
                if elapsed != reported:
                    print(f'  {name}: {self.sim-start:.1f}/{duration} 仿真秒', flush=True)
                    reported = elapsed

        def stop_motion(self):
            for _ in range(10):
                self.send()
                time.sleep(.05)

    return Capture()


def stop_process(process):
    if process is None:
        return
    # Only signal the process group created by this invocation.
    for sig, seconds in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=seconds)
            return
        except subprocess.TimeoutExpired:
            pass
    raise RuntimeError('Child process did not exit')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pilot', type=Path, default=DEFAULT_PILOT)
    parser.add_argument('--reference-backoff-m', type=float, default=0.,
                        help='Move BOTH initial and returned reference poses backward before capture')
    parser.add_argument('--assess-recovery', action='store_true',
                        help='After six-method comparison, audit same-voxel recovery input and outcomes')
    parser.add_argument('--manual-views', action='store_true',
                        help='Choose three views with a separate keyboard terminal; Enter starts each fixed hold')
    parser.add_argument('--check-only', action='store_true', help='Read saved poses and runtime dependencies; do not launch')
    args = parser.parse_args()
    if args.manual_views:
        args.assess_recovery = True
        if args.reference_backoff_m:
            parser.error('Manual views and an automatic reference backoff are separate protocols')
    transition_limit = 180. if args.manual_views else 60.
    input_p0 = load_pose(args.pilot / 'config/reference_pose.yaml')
    p0 = reference_pose(input_p0, args.reference_backoff_m)
    p1 = load_pose(args.pilot / 'config/perturbed_pose.yaml')
    if args.manual_views:
        print('出生候选位姿：', p0, '；三个观察位姿由你手动选择。', flush=True)
    else:
        print('参考位姿 P0:', p0, '\n扰动位姿 P1:', p1, flush=True)
    if args.reference_backoff_m:
        print(f'参考及返回位置预先后退 {args.reference_backoff_m:.2f} m；是否提供正确恢复输入以结果为准。', flush=True)
    if args.manual_views:
        print('流程：手动参考30秒 → 手动不利20秒 → 手动恢复90秒；每阶段回车开始，自动比较及诊断。', flush=True)
    else:
        print('流程：P0 30秒 → P1 20秒 → P0 90秒；自动比较现有六方法。', flush=True)
    subprocess.run([sys.executable, str(REPO / 'scripts/check_b_disk_runtime.py'),
                    '--backend', 'segformer', '--ontology-profile', 'indoor7'], check=True)
    if args.check_only:
        print('PRECHECK_COMPLETE（未启动仿真）')
        return
    if args.manual_views and not sys.stdin.isatty():
        raise RuntimeError('Run manual capture in an interactive terminal, without piping its input')
    if os.environ.get('ROS_DOMAIN_ID') != '216' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use run_quality_comparison.sh to select the simulation environment')
    with socket.socket() as sock:
        sock.settimeout(1.)
        if sock.connect_ex(('127.0.0.1', 11357)) == 0:
            raise RuntimeError('Gazebo port 11357 is occupied; stop the previous simulation first')

    from semantic_mapping.offline.prepare_fusion_reference import KITCHEN_ROI
    root = WS / 'indoor_benchmark_runs/aws_small_house'
    purpose = ('_手动恢复预试验_' if args.manual_views else
               '_自然恢复测试_' if args.assess_recovery else '_quality_comparison_')
    run = Path(tempfile.mkdtemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S') + purpose, dir=root))
    (run / 'config').mkdir()
    print('本次输出：', run, flush=True)
    for name in ('reference_pose.yaml', 'perturbed_pose.yaml'):
        shutil.copy2(args.pilot / 'config' / name, run / 'config' / name)
    for name in ('semantic_mapping_sim_indoor.yaml', 'fast_lio_sim_pointcloud2.yaml', 'benchmark/small_house_manifest.yaml'):
        shutil.copy2(REPO / 'config' / name, run / 'config' / Path(name).name)
    shutil.copy2(__file__, run / 'config/capture_runner.py')
    if args.assess_recovery:
        shutil.copy2(REPO / 'semantic_mapping/offline/assess_natural_recovery.py',
                     run / 'config/recovery_assessor.py')
    for name, command in [('source_head.txt', ['git', 'rev-parse', 'HEAD']),
                          ('source_status.txt', ['git', 'status', '--short', '--branch'])]:
        (run / 'config' / name).write_text(subprocess.check_output(command, cwd=REPO, text=True))
    write_json(run / 'config/protocol.json', {
        'pilot': str(args.pilot), 'p0': None if args.manual_views else p0,
        'p1': None if args.manual_views else p1, 'initial_spawn_pose': p0,
        'durations_sim_sec': [30, 20, 90],
        'input_reference_pose': input_p0, 'reference_backoff_m': args.reference_backoff_m,
        'assess_recovery': args.assess_recovery,
        'manual_views': args.manual_views,
        'error_cohort_origin': 'transition_to_clear' if args.manual_views else 'clear_2',
        'actual_manual_views_file': 'config/manual_views.json' if args.manual_views else None,
        'transition_limit_sim_sec': transition_limit, 'position_tolerance_m': POSITION_TOLERANCE,
        'yaw_tolerance_rad': YAW_TOLERANCE, 'phase_time_tolerance_sec': 1.,
        'roi_world_xyz': KITCHEN_ROI, 'roi_basis': 'Existing kitchen ROI, fixed before this capture; not selected by method outcomes',
        'control': ('Manual keyboard view selection with ground-truth stop/hold checks; exploratory, no navigation acceptance'
                    if args.manual_views else 'Ground-truth planar pose feedback with CHAMP lateral motion; no navigation acceptance'),
        'reference_range_compensation_m': 0, 'independent_recordings': 1})
    (run / 'README.md').write_text('# 单次连续采集与六方法对比\n\n'
        '复用预试验 P0/P1；从 P0 附近出生并停稳，30–20–90 仿真秒。\n'
        '两点间使用低速平面反馈移动，允许侧移；与旧手动轨迹不同。\n'
        '使用既有厨房局部评价区域，覆盖其中可关联表面；不声称单实例或全场景真值。\n'
        '几何参考和代表图像仍需人工核验。只统计一次独立采集，不代表重复性或泛化。\n'
        '现有六方法包含预算/源身份/时间消融及两个帧平均基线；纯预算质量关闭消融尚未实现。\n'
        '状态见 run_status.json，采集核验见 capture_check.json，方法结果见 comparison/README.md。\n')
    if args.manual_views:
        (run / 'README.md').write_text('# 手动恢复视角预试验\n\n'
            '操作者在厨房 ROI 内选同一把椅子的同一侧表面，参考/不利/恢复分别固定观察30/20/90仿真秒。\n'
            '每次切换最多180仿真秒；寻找视角的过程完整记录。终端回车请求开始，实际停稳后自动打标。\n'
            '期间不发布自动导航；选择视角时由键盘控制，计时观察时程序发布零速。\n'
            '实际三个位姿在 config/manual_views.json，源预试验 YAML 仅用于初始出生位置。\n'
            '操作者可以参考模型预测寻找视角，因此本条属于可行性探索，不能作为预先冻结条件的正式测试集。\n'
            '六方法共享全部原始输入；恢复专项在不利观察结束时固定错误集合，单列到位时已正确的体素。\n'
            '恢复稳定和正确新源检查使用 clear_2 停稳后的真实更新，不靠转场、重复图像凑新源。\n'
            '结果：comparison/README.md、recovery/README.md；整轮状态：run_status.json。\n')
    elif args.assess_recovery:
        with (run / 'README.md').open('a') as output:
            output.write('\n## 自然恢复输入可行性测试\n\n'
                f'参考和返回位姿均沿原朝向后退 {args.reference_backoff_m:.2f} m；'
                '扰动位姿不变。实际坐标在 config/protocol.json，原始位姿 YAML 为输入快照。\n'
                '位姿在采集前确定，不按哪种融合方法获胜选择。新视角尚未证明正确，'
                '本次首先核验同一错误体素能否获得正确新输入。\n'
                '输入与恢复诊断见 recovery/README.md；NO_CORRECT_REOBSERVATION 等状态'
                '不表示融合能力失败。所有失败类和无覆盖样本保留。\n')
    env = {**os.environ, 'ROS_LOG_DIR': str(run / 'ros_logs')}
    status = {'status': 'starting', 'run': str(run)}
    write_json(run / 'run_status.json', status)
    launch = bag = node = None
    logs = []
    import rclpy
    try:
        rclpy.init()
        node = controller(run)
        node.manual_views = args.manual_views
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=.05)
        if node.count_publishers('/clock') or node.count_publishers('/cmd_vel_champ') > (2 if args.manual_views else 1):
            raise RuntimeError('Existing simulation/control detected in domain 216')
        launch_log = (run / 'simulation.log').open('w')
        bag_log = (run / 'record.log').open('w')
        logs.extend([launch_log, bag_log])
        # Only this process may read the capture terminal. rosbag's keyboard
        # handler otherwise consumes Enter and changes the shared terminal mode.
        bag = subprocess.Popen(['ros2', 'bag', 'record', '--use-sim-time', '--storage', 'sqlite3',
                                '-o', str(run / 'sensors'), *TOPICS],
                               env=env, stdin=subprocess.DEVNULL, stdout=bag_log,
                               stderr=subprocess.STDOUT, start_new_session=True)
        launch = subprocess.Popen(['ros2', 'launch', 'semantic_mapping', 'semantic_sim.launch.py',
            'ontology_profile:=indoor7', 'world:=aws_small_house', 'navigation_enabled:=false',
            'confirmation_policy:=none', 'gui:=true', 'rviz:=true', 'ros_domain_id:=216',
            'gazebo_master_uri:=http://127.0.0.1:11357', 'seed:=20261024',
            f'world_init_x:={p0[0]}', f'world_init_y:={p0[1]}', 'world_init_z:=0.35',
            f'world_init_heading:={p0[2]}', f'fusion_trace_dir:={run / "fusion_trace"}'],
            env=env, stdin=subprocess.DEVNULL, stdout=launch_log,
            stderr=subprocess.STDOUT, start_new_session=True)
        node.children = [launch, bag]
        print('等待定位、完整后验和录包就绪……', flush=True)
        node.wait_ready()
        for name in ('segformer_node', 'ga_bsvm_node'):
            with (run / 'config' / f'{name}_actual.yaml').open('w') as output:
                subprocess.run(['ros2', 'param', 'dump', '/' + name], env=env,
                               stdout=output, check=True, timeout=30)
        # Parameter CLI calls block this executor; refresh all subscriptions before
        # applying movement freshness checks to queued messages.
        node.wait_ready()
        status['status'] = 'recording'
        write_json(run / 'run_status.json', status)
        if args.manual_views:
            manual_sequence(node, run, transition_limit)
        else:
            node.move(p0)
            node.hold('clear_1', p0, 30)
            node.mark('transition_to_oblique')
            node.move(p1)
            node.hold('oblique', p1, 20)
            node.mark('transition_to_clear')
            node.move(p0)
            node.hold('clear_2', p0, 90)
        node.mark('end')
        # Keep simulation running while phase and final sensor packets reach the bag.
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            node.tick()
            node.send()
        node.stop_motion()
        stop_process(bag)
        bag = None
        stop_process(launch)
        launch = None
        if args.manual_views:
            check_capture(run, transition_limit=transition_limit)
        else:
            check_capture(run)
        status['status'] = 'comparing'
        write_json(run / 'run_status.json', status)
        print('采集完成，自动比较六种方法；无需再操作 Gazebo。', flush=True)
        print('离线日志：', run / 'comparison.log', flush=True)
        with (run / 'comparison.log').open('w') as output:
            subprocess.run([sys.executable, '-u', '-m', 'semantic_mapping.offline.validate_quality_budget',
                '--run', str(run), '--output', str(run / 'comparison'),
                '--phases', str(run / 'config/phases_recorded.json'),
                '--roi', *map(str, KITCHEN_ROI), '--reference-range-compensation-m', '0'],
                cwd=REPO, env=env, stdout=output, stderr=subprocess.STDOUT, check=True)
        if args.assess_recovery:
            status['status'] = 'assessing_recovery'
            write_json(run / 'run_status.json', status)
            print('正在检查同一批错误体素的正确新输入与稳定恢复……', flush=True)
            from semantic_mapping.offline.assess_natural_recovery import assess
            if args.manual_views:
                recovery = assess(run, run / 'recovery', cohort_origin='transition_to_clear')
            else:
                recovery = assess(run, run / 'recovery')
            status['recovery_verdict'] = recovery['verdict']
            print('自然恢复诊断：', recovery['verdict'], recovery['interpretation'], flush=True)
            print('自然恢复报告：', run / 'recovery/README.md', flush=True)
        status['status'] = 'completed'
        print('全部计算完成。对比报告：', run / 'comparison/README.md', flush=True)
        print('这是一次采集的结果；是否有效以指标与参考核验为准。', flush=True)
    except BaseException as error:
        status.update(status='aborted' if isinstance(error, KeyboardInterrupt) else 'failed',
                      error=f'{type(error).__name__}: {error}')
        if node is not None:
            try:
                node.stop_motion()
                if bag is not None and bag.poll() is None and node.sim is not None:
                    node.mark('abort')
                    time.sleep(.3)
            except Exception:
                pass
        print('本轮停止，数据已保留：', run, '\n原因：', status['error'], flush=True)
        raise
    finally:
        try:
            stop_process(bag)
        finally:
            stop_process(launch)
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for log in logs:
                log.close()
            write_json(run / 'run_status.json', status)


if __name__ == '__main__':
    main()

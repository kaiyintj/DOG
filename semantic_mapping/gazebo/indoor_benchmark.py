"""Run one isolated indoor Gazebo case and write a deletable raw run."""

import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import traceback
from urllib.parse import urlparse
import xml.etree.ElementTree as ET

import numpy as np
import psutil
from scipy.spatial.transform import Rotation
import yaml

from semantic_mapping.gazebo.experiment_run import OwnedExperiment
from semantic_mapping.runtime.ovn.query_parser import parse_query, load_aliases
from semantic_mapping.runtime.ovn.verification import QUERY_CATEGORIES


MAX_POSE_PAIR_SKEW_SEC = 0.15


def _pose_matrix(pose, frame):
    if pose['frame'] != frame:
        raise ValueError(f'Expected {frame} pose, received {pose["frame"]}')
    position = np.asarray(pose['position'], dtype=float)
    quaternion = np.asarray(pose['orientation'], dtype=float)
    if position.shape != (3,) or quaternion.shape != (4,):
        raise ValueError('Invalid pose dimensions')
    if not np.isfinite(position).all() or not np.isfinite(quaternion).all():
        raise ValueError('Non-finite pose')
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    transform[:3, 3] = position
    return transform


def evaluate_case(case, recording):
    """Score observed results, keeping model origins and unmeasured metrics explicit."""
    metrics = {name: 'not_evaluated' for name in (
        'safe_approach_surface_distance', 'valid_goal_rate', 'collision_rate',
        'navigation_success_rate', 'spl')}
    result = {
        'passed': False,
        'reason': recording.get('termination', 'incomplete'),
        'acceptance_scope': 'not_passed',
        'metrics': metrics,
    }
    if not recording.get('readiness', {}).get('passed'):
        return result
    if (case.get('motion_revisit')
            and not recording.get('motion_observation', {}).get('completed')):
        result['reason'] = 'motion_revisit_not_completed'
        return result
    if case['expected'] == 'start_validation':
        passed = (
            recording.get('termination') == 'start_validation_complete'
            and bool(recording.get('alignment'))
            and bool(recording.get('stationary'))
            and not recording.get('target_poses')
            and not recording.get('goal_poses')
            and not recording.get('bridge_events'))
        result.update(
            passed=passed,
            reason='start_validation_pass' if passed else 'start_validation_failed',
            acceptance_scope='start_validation' if passed else 'not_passed',
        )
        return result
    query = recording.get('query', {})
    targets, goals = recording.get('target_poses', []), recording.get('goal_poses', [])
    if not query.get('sent'):
        result['reason'] = 'query_not_sent'
        return result
    if case['expected'] == 'no_target_or_goal':
        metrics['false_goal_publication'] = bool(goals)
        passed = (
            recording['termination'] == 'observation_complete'
            and query.get('ack') == case['query_status']
            and query.get('observed_wall_sec', 0) >= case['negative_observation_wall_sec']
            and query.get('observed_sim_sec', 0) > 0
            and not targets and not goals and not recording.get('bridge_events'))
        result.update(
            passed=passed,
            reason='negative_pass' if passed else 'negative_failed',
            acceptance_scope='fail_closed_case' if passed else 'not_passed',
        )
        return result
    if not targets or query.get('ack') != 'accepted':
        return result
    try:
        alignment = recording['alignment']
        truth, estimate = alignment['truth'], alignment['estimate']
        if abs(truth['stamp'] - estimate['stamp']) > MAX_POSE_PAIR_SKEW_SEC:
            raise ValueError('Unsynchronized world/odom alignment')
        world_from_odom = _pose_matrix(truth, 'world') @ np.linalg.inv(
            _pose_matrix(estimate, 'odom'))
        target = targets[-1]
        if target['stamp'] < query['stamp']:
            raise ValueError('Pre-query target pose cannot satisfy a case')
        target_world = (world_from_odom @ _pose_matrix(target, 'odom'))[:3, 3]
        candidates = [t for t in case['targets'] if t['class'] == case['target_class']]
        if not candidates or case['instance_policy'] != 'nearest_same_class_gt':
            raise ValueError('A smoke case requires same-class GT model origins')
        nearest = min(candidates, key=lambda t: math.dist(target_world[:2], t['pose'][:2]))
        if case.get('target_color'):
            pubs = []
            for item in targets:
                pos = (world_from_odom @ _pose_matrix(item, 'odom'))[:3, 3]
                gt = min(candidates, key=lambda x: math.dist(pos[:2], x['pose'][:2]))
                distance = math.dist(pos[:2], gt['pose'][:2])
                pubs.append(dict(estimated_world_xyz=pos.tolist(), nearest_gt_id=gt['id'],
                                 nearest_gt_color=gt.get('color'), distance_xy_m=distance,
                                 matches=bool(distance <= case['target_origin_tolerance_xy_m']
                                              and gt.get('color') == case['target_color'])))
            metrics['attribute_publications'] = pubs
        metrics.update(
            nearest_gt_id=nearest['id'], target_world_xyz=target_world.tolist(),
            target_to_gt_model_origin_xy_m=math.dist(target_world[:2], nearest['pose'][:2]),
            target_to_gt_model_origin_3d_m=math.dist(target_world, nearest['pose'][:3]),
            goal_to_estimated_target_xy_m='not_evaluated',
            final_robot_to_goal_gt_xy_m='not_evaluated')
        if not goals:
            result['reason'] = 'safe_approach_not_published'
            return result
        goal = goals[-1]
        if goal['stamp'] < query['stamp']:
            raise ValueError('Pre-query goal pose cannot satisfy a case')
        goal_world = (world_from_odom @ _pose_matrix(goal, 'odom'))[:3, 3]
        final_truth = _pose_matrix(recording['final_robot']['truth'], 'world')[:3, 3]
        metrics.update(
            goal_world_xyz=goal_world.tolist(),
            goal_to_estimated_target_xy_m=math.dist(goal_world[:2], target_world[:2]),
            final_robot_to_goal_gt_xy_m=math.dist(goal_world[:2], final_truth[:2]))
        accepted = {(event['sequence'], event.get('nav2_goal_id'))
                    for event in recording['bridge_events'] if event['event'] == 'ACCEPTED'}
        completed = any(
            event['event'] == 'SUCCEEDED' and event['sequence'] == len(goals)
            and event.get('nav2_goal_id')
            and (event['sequence'], event['nav2_goal_id']) in accepted
            for event in recording['bridge_events'])
        passed = (
            recording['termination'] == 'nav_terminal' and completed
            and recording.get('stop_observation', {}).get('passed') is True
            and metrics['target_to_gt_model_origin_xy_m'] <= case['target_origin_tolerance_xy_m']
            and metrics['final_robot_to_goal_gt_xy_m'] <= .5
            and (not case.get('target_color')
                 or all(x['matches'] for x in metrics['attribute_publications'])))
        result.update(
            passed=bool(passed),
            reason='navigation_chain_smoke_pass' if passed else 'navigation_failed',
            acceptance_scope='functional_chain_only' if passed else 'not_passed',
            formal_safe_approach_passed=False,
        )
    except (KeyError, TypeError, ValueError) as exc:
        result['reason'] = f'invalid_observation: {exc}'
    return result


def _load_case(manifest_path, case_id, *, warmup_sim_sec=None):
    manifest = yaml.safe_load(manifest_path.read_text())
    if manifest.get('schema_version') != 1:
        raise ValueError('Unsupported benchmark manifest schema_version')
    if not manifest.get('scenario_id'):
        raise ValueError('Benchmark manifest requires scenario_id')
    matches = [entry for entry in manifest['cases'] if entry['id'] == case_id]
    if len(matches) != 1:
        raise ValueError(f'Unknown case or duplicate id: {case_id}')
    case = {**manifest, **matches[0]}
    if warmup_sim_sec is not None:
        case['warmup_sim_sec'] = warmup_sim_sec
    if case.get('query_backend') != 'ovn':
        raise ValueError('Use an OVN manifest (query_backend: ovn); '
                         'closed-set cases require their historical revision')
    case.pop('cases')
    starts = [entry for entry in case.pop('robot_starts') if entry['id'] == case['start']]
    if len(starts) != 1:
        raise ValueError(f'Unknown robot start: {case["start"]}')
    case['robot_start'] = starts[0]
    from ament_index_python.packages import get_package_share_directory

    world = (Path(get_package_share_directory(case['world_package']))
             / 'worlds' / case['world_file'])
    root = ET.parse(world).getroot().find('world')
    if case['gt_frame'] != 'world' or case['gt_reference'] != 'sdf_top_level_model_origin':
        raise ValueError('Only explicit world-frame SDF model-origin GT is supported')
    absent_assets = case.get('world_absent_assets', [])
    if (not isinstance(absent_assets, list)
            or any(not isinstance(asset, str) or not asset for asset in absent_assets)):
        raise ValueError('world_absent_assets must be a list of asset URIs')
    world_assets = {uri.text for uri in root.iter('uri') if uri.text}
    unexpected_assets = sorted(set(absent_assets) & world_assets)
    if unexpected_assets:
        raise ValueError(f'Expected world-absent asset is present: {unexpected_assets[0]}')
    for target in case['targets']:
        model = root.find(f'model[@name="{target["gazebo_model"]}"]')
        if model is None:
            raise ValueError(f'GT model missing: {target["gazebo_model"]}')
        pose = model.find('pose')
        if pose is None:
            pose = model.find('include/pose')
        if (pose is None or pose.get('relative_to', '') or pose.get('frame', '')
                or [float(v) for v in pose.text.split()] != target['pose']
                or model.findtext('include/uri') != target['asset']):
            raise ValueError(f'GT pose/asset does not match SDF: {target["id"]}')
    case['world_path'] = str(world.resolve())
    if case['expected'] not in (
            'navigation_success', 'no_target_or_goal', 'start_validation'):
        raise ValueError('Unsupported expected outcome')
    if case['expected'] != 'start_validation':
        try:
            package = Path(get_package_share_directory('semantic_mapping'))
            vocab = package / 'config/ovn_vocabulary.yaml'
            parsed = parse_query(case['query'], load_aliases(vocab if vocab.is_file() else None))
            policy = case.get('verify_policy', 'none')
            partition = case.get('verification_partition', 'P0')
            if parsed.dimensions and (policy != 'static' or partition != 'P0'):
                raise ValueError('attribute query requires Static-P0')
            if parsed.category not in QUERY_CATEGORIES and policy != 'none' and partition != 'P0':
                raise ValueError('new category requires P0')
            status = 'accepted'
        except (ValueError, TypeError):
            status = 'unsupported'
        if status == 'accepted' and case['expected'] == 'navigation_success':
            if parsed.attributes:
                raise ValueError('strict benchmark acceptance does not support material/style GT')
            if case.get('target_class') != parsed.category:
                raise ValueError('navigation success requires target_class to match query '
                                 'category')
            if parsed.colors:
                if case.get('target_color') != parsed.colors[0]:
                    raise ValueError('attribute success case requires explicit color GT')
                if not any(x.get('color') == case['target_color'] and x['class'] == parsed.category
                           for x in case['targets']):
                    raise ValueError('no registered target of requested color')
        expected = 'accepted' if case['expected'] == 'navigation_success' else case['query_status']
        if status != expected:
            raise ValueError(f'Case expects {expected}, OVN gives {status}')
        if case['expected'] == 'no_target_or_goal' and status == 'accepted' and not absent_assets:
            raise ValueError('Accepted absent-target control requires world_absent_assets')
    case.setdefault('startup_timeout_wall_sec', 180.0)
    case.setdefault('query_timeout_sim_sec', 90.0)
    case.setdefault('stop_observation_sim_sec', 5.0)
    for name in ('startup_timeout_wall_sec', 'warmup_sim_sec', 'query_timeout_wall_sec',
                 'query_timeout_sim_sec', 'stop_observation_sim_sec',
                 'negative_observation_wall_sec'):
        if not math.isfinite(float(case[name])) or float(case[name]) <= 0:
            raise ValueError(f'{name} must be finite and positive')
    if not isinstance(case['seed'], int) or not 0 <= case['seed'] < 2**32:
        raise ValueError('seed must be a Gazebo uint32')
    if case.get('mapping_pitch_rad'):
        pitch, hold = float(case['mapping_pitch_rad']), float(case['mapping_pitch_hold_sim_sec'])
        if not math.isfinite(pitch) or not 0 < pitch <= .3 or not math.isfinite(hold) or hold <= 0:
            raise ValueError('Mapping sweep requires pitch in (0,.3] and a positive hold')
    if case.get('motion_revisit'):
        if case.get('gt_scoring_only'):
            raise ValueError('The legacy motion revisit preflight requires live GT checks')
        motion = case['motion_revisit']
        for key in ('distance_m', 'turn_rad', 'hold_sim_sec', 'timeout_wall_sec'):
            if not math.isfinite(float(motion[key])) or float(motion[key]) <= 0:
                raise ValueError(f'motion_revisit.{key} must be finite and positive')
        if motion['distance_m'] > .5 or motion['turn_rad'] > math.pi:
            raise ValueError('Motion revisit supports a short drive and at most a half turn')
    start_values = [*starts[0]['pose'], starts[0]['spawn_height_m']]
    if len(start_values) != 4 or not all(math.isfinite(float(v)) for v in start_values):
        raise ValueError('Invalid spawn pose')
    if case['expected'] == 'navigation_success':
        tolerance = float(case['target_origin_tolerance_xy_m'])
        if not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError('Positive model-origin XY tolerance required')
    return case


def main(argv=None):
    """Run one fresh local simulation and write a non-overwriting result directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest', required=True, type=Path)
    parser.add_argument('--case', required=True)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--nav-params-file', type=Path,
                        help='Override the default Go2 geometric Nav2 parameters file.')
    parser.add_argument('--warmup-sim-sec', type=float,
                        help='Override the manifest warmup duration in simulation seconds.')
    args = parser.parse_args(argv)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    report = {
        'format': 'semantic_mapping_gazebo_run',
        'format_version': 1,
        'passed': False,
        'reason': 'preflight_incomplete',
        'case_id': args.case,
    }
    if os.environ.get('OVN_RECORD_TIMING') == '1':
        timing_file = output / 'record_dir' / 'timing.jsonl'
        timing_file.parent.mkdir()
        os.environ['OVN_TIMING_PATH'] = str(timing_file)
        report['timing_file'] = str(timing_file.relative_to(output))
    observer = process = None
    experiment = OwnedExperiment()
    exit_code = 2
    try:
        case = _load_case(args.manifest, args.case, warmup_sim_sec=args.warmup_sim_sec)
        report['case'] = case
        report['scenario'] = {
            'id': case['scenario_id'],
            'world_package': case['world_package'],
            'world_file': case['world_file'],
            'source_commit': case.get('source_commit'),
        }
        report['profile'] = case['ontology_profile']
        domain = int(os.environ.get('ROS_DOMAIN_ID', '216'))
        uri = os.environ.get('GAZEBO_MASTER_URI', 'http://127.0.0.1:11357')
        address = urlparse(uri)
        if not 1 <= domain <= 232:
            raise ValueError('Use an isolated nonzero ROS_DOMAIN_ID (1..232)')
        if (address.scheme != 'http' or address.hostname not in ('127.0.0.1', 'localhost')
                or address.port is None or not 1024 <= address.port <= 65535):
            raise ValueError('Gazebo master must be an explicit localhost port >=1024')
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', address.port))
        os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
                          GAZEBO_MASTER_URI=uri, ROS_LOG_DIR=str(output / 'ros_logs'),
                          GAZEBO_MODEL_DATABASE_URI='')
        report['isolation'] = {'ros_domain_id': domain, 'gazebo_master_uri': uri,
                               'ros_localhost_only': True}
        from semantic_mapping.gazebo.observation import BenchmarkObserver

        observer = BenchmarkObserver(case)
        observer.output_directory = output
        observer.require_empty_domain()
        start = case['robot_start']
        command = [
            'ros2', 'launch', 'semantic_mapping', 'semantic_sim.launch.py',
            'gui:=false', 'rviz:=false',
            f'ontology_profile:={case["ontology_profile"]}',
            f'world:={case["world_path"]}', f'seed:={case["seed"]}',
            f'ros_domain_id:={domain}', f'gazebo_master_uri:={uri}',
            f'world_init_x:={start["pose"][0]}', f'world_init_y:={start["pose"][1]}',
            f'world_init_z:={start["spawn_height_m"]}',
            f'world_init_heading:={start["pose"][2]}',
            'query_backend:=ovn',
            f'evidence_mode:={case.get("evidence_mode", "bounded_views")}',
            f'ovn_explore_enabled:={str(case.get("explore_enabled", True)).lower()}',
        ]
        os.environ['OVN_APPROACH_RECORD_DIR'] = str(output / 'approach')
        if 'verify_policy' in case:
            policy = case['verify_policy']
            command.append(f'verify_policy:={policy}')
            if policy != 'none':
                command.append(f'record_dir:={output / "record_dir"}')
        if 'verification_partition' in case:
            command.append(f'verification_partition:={case["verification_partition"]}')
        if args.nav_params_file:
            command.append(f'nav_params_file:={args.nav_params_file.resolve()}')
        report['command'] = command
        exit_code = 1
        with (output / 'simulation.log').open('w') as log:
            process = experiment.start(
                command, stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy(),
                start_new_session=True)
            if observer.timing:
                experiment.start([sys.executable, '-m', 'semantic_mapping.gazebo.timing_resources',
                                  str(process.pid)], stderr=log)
            observer.observe(process)
            if observer.timing:
                now = time.monotonic()
                stable = observer.recording
                observer.timing.emit('terminal', sim_ns=round(stable.get('sim_time', 0.) * 1e9),
                                     reason=stable['termination'],
                                     clock_age_wall_sec=(None if observer.clock_wall is None
                                                         else now - observer.clock_wall),
                                     last_ovn_observation_sec=observer.last.get(
                                         'ovn_observations', (None,))[0])
            report['recording'] = observer.recording
            report.update(evaluate_case(case, observer.recording))
            if report.get('metrics', {}).get('nearest_gt_id'):
                from semantic_mapping.offline.static_geometry import load_target_references
                reference = load_target_references(case)[report['metrics']['nearest_gt_id']]
                report['geometry_reference'] = reference.measure(
                    np.asarray(report['metrics']['target_world_xyz']))
            try:
                children = psutil.Process(process.pid).children(recursive=True)
                report['gazebo_commands'] = [
                    child.cmdline() for child in children
                    if child.name() == 'gzserver']
            except psutil.NoSuchProcess:
                report['gazebo_commands'] = []
            exit_code = 0 if report['passed'] else 1
    except (Exception, KeyboardInterrupt) as exc:
        report.update(passed=False, reason=f'{type(exc).__name__}: {exc}')
        report['error_traceback'] = traceback.format_exc()
        if observer is not None:
            report['recording'] = observer.recording
    finally:
        remaining = experiment.stop()
        report['remaining_owned_pids'] = remaining
        if remaining:
            report.update(passed=False, reason='owned_process_cleanup_incomplete')
            exit_code = 1
        if observer is not None:
            if getattr(observer, 'poses', None) is not None:
                observer.recording['trajectory'] = {
                    name: list(values) for name, values in observer.poses.items()}
            observer.close()
        (output / 'result.json').write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    print(json.dumps({'passed': report['passed'], 'reason': report['reason'],
                      'result': str(output / 'result.json')}, ensure_ascii=False), flush=True)
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())

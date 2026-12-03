"""Independent target-navigation acceptance from an explicit contract and evidence.

GT geometry is confined to this scoring module. Functional arrival, contact
coverage and full geometric safety remain separate outcomes.
"""

from dataclasses import asdict, dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class CameraModel:
    offset_xyz: tuple = (.30, 0., .14)
    horizontal_fov_rad: float = 1.2217
    image_width: int = 640
    image_height: int = 480
    near_m: float = .02
    far_m: float = 20.
    max_rays: int = 400


DEFAULT_CAMERA = CameraModel()


@dataclass(frozen=True)
class AcceptanceContract:
    target_class: str = 'chair'
    primary_success_radius_m: float = 1.5
    stop_window_sim_sec: float = 5.
    max_stop_displacement_m: float = .05
    last_linear_speed_max_mps: float = .001
    last_angular_speed_max_radps: float = .001
    require_action_succeeded: bool = True
    require_plan: bool = False
    require_normal_foot_contacts: bool = True
    require_known_free_path_and_valid_footprint: bool = True
    contact_start_sim_sec: float = 0.
    contact_max_gap_sim_sec: float = .5
    contact_edge_tolerance_sim_sec: float = .5
    camera: CameraModel = DEFAULT_CAMERA

    @classmethod
    def from_mapping(cls, values):
        """Read current and historical contract fields without consulting a directory."""
        fields = cls.__dataclass_fields__
        params = {key: values[key] for key in fields if key in values and key != 'camera'}
        camera = values.get('camera', {})
        params['camera'] = CameraModel(**camera)
        contract = cls(**params)
        if (not math.isfinite(contract.primary_success_radius_m)
                or contract.primary_success_radius_m <= 0):
            raise ValueError('A finite positive target radius is required')
        return contract


def footprint_distance(point_xy, triangles):
    """Distance to visual triangles projected into XY, including their interiors."""
    t = triangles[:, :, :2]
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    p = np.broadcast_to(np.asarray(point_xy, float), a.shape)

    def cross(u, v, w):
        return ((v[:, 0] - u[:, 0]) * (w[:, 1] - u[:, 1])
                - (v[:, 1] - u[:, 1]) * (w[:, 0] - u[:, 0]))

    d1, d2, d3 = cross(a, b, p), cross(b, c, p), cross(c, a, p)
    inside = ((d1 >= 0) & (d2 >= 0) & (d3 >= 0)) | ((d1 <= 0) & (d2 <= 0) & (d3 <= 0))
    if np.any(inside & (np.abs(cross(a, b, c)) > 1e-12)):
        return 0.
    distances = []
    for first, second in ((a, b), (b, c), (c, a)):
        edge = second - first
        fraction = np.clip(((p - first) * edge).sum(1)
                           / np.maximum((edge * edge).sum(1), 1e-12), 0, 1)
        distances.append(np.linalg.norm(first + fraction[:, None] * edge - p, axis=1))
    return float(np.min(distances))


def _blocked(origin, point, triangles):
    if not len(triangles):
        return False
    direction = point - origin
    length = float(np.linalg.norm(direction))
    direction /= length
    e1, e2 = triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    h = np.cross(direction, e2)
    a = (e1 * h).sum(1)
    valid = np.abs(a) > 1e-12
    f = np.divide(1., a, out=np.zeros_like(a), where=valid)
    s = origin - triangles[:, 0]
    u = f * (s * h).sum(1)
    q = np.cross(s, e1)
    v = f * (direction * q).sum(1)
    t = f * (e2 * q).sum(1)
    return bool(np.any(valid & (u >= 0) & (v >= 0) & (u + v <= 1)
                       & (t > 1e-3) & (t < length - .01)))


def line_of_sight(truth, triangles, occluders, camera=DEFAULT_CAMERA):
    rotation = Rotation.from_quat(truth['orientation']).as_matrix()
    origin = np.asarray(truth['position'], float) + rotation @ np.asarray(camera.offset_xyz)
    points = np.concatenate((triangles.mean(1), triangles.reshape(-1, 3)))
    local = (points - origin) @ rotation
    x = local[:, 0]
    tan_h = math.tan(camera.horizontal_fov_rad / 2)
    tan_v = tan_h * camera.image_height / camera.image_width
    distance = np.linalg.norm(local, axis=1)
    in_view = ((x > 1e-6) & (np.abs(local[:, 1]) <= tan_h * x)
               & (np.abs(local[:, 2]) <= tan_v * x)
               & (distance >= camera.near_m) & (distance <= camera.far_m))
    candidates = points[in_view]
    result = {'camera_world_xyz': origin.tolist(), 'points_in_frustum': len(candidates),
              'rays_tested': 0, 'visible_rays': 0}
    if not len(candidates):
        return result
    if len(candidates) > camera.max_rays:
        candidates = candidates[np.random.default_rng(0).choice(
            len(candidates), camera.max_rays, replace=False)]
    if len(occluders):
        lo = np.minimum(candidates.min(0), origin) - .05
        hi = np.maximum(candidates.max(0), origin) + .05
        occluders = occluders[np.all((occluders.max(1) >= lo)
                                     & (occluders.min(1) <= hi), axis=1)]
    result.update(rays_tested=len(candidates),
                  visible_rays=sum(not _blocked(origin, point, occluders) for point in candidates))
    return result


def _stopped(recording, contract):
    stop = recording.get('stop_observation') or {}
    command = stop.get('final_command') or {}
    linear = math.hypot(command.get('linear_x', math.inf), command.get('linear_y', math.inf))
    return (stop.get('passed') is True
            and stop.get('observed_sim_sec', 0) >= contract.stop_window_sim_sec
            and stop.get('max_displacement_xy_m', math.inf) <= contract.max_stop_displacement_m
            and linear <= contract.last_linear_speed_max_mps
            and abs(command.get('angular_z', math.inf)) <= contract.last_angular_speed_max_radps)


def evaluate_task(recording, references, occluders, contract, contact=None,
                  geometry_evidence=None, skipped_occluders=()):
    """Return independent functional, contact and full acceptance outcomes."""
    goals, events = recording.get('goal_poses', []), recording.get('bridge_events', [])
    accepted = {(event['sequence'], event.get('nav2_goal_id')) for event in events
                if event['event'] == 'ACCEPTED' and event.get('nav2_goal_id')}
    action = bool(goals) and any(
        event['event'] == 'SUCCEEDED' and event['sequence'] == len(goals)
        and (event['sequence'], event.get('nav2_goal_id')) in accepted for event in events)
    truth = (recording.get('final_robot') or {}).get('truth')
    measurements = []
    if truth:
        for instance, ref in references.items():
            if ref.class_name != contract.target_class:
                continue
            other = [triangles for name, triangles in occluders.items() if name != instance]
            blockers = np.concatenate(other) if other else np.empty((0, 3, 3))
            distance = footprint_distance(truth['position'][:2], ref.triangles)
            los = line_of_sight(truth, ref.triangles, blockers, contract.camera)
            measurements.append({'instance_id': instance, 'distance_xy_m': distance,
                                 'within_radius': distance <= contract.primary_success_radius_m,
                                 'los': los['visible_rays'] > 0, 'line_of_sight': los})
    measurements.sort(key=lambda item: item['distance_xy_m'])
    qualifying = [item for item in measurements if item['within_radius'] and item['los']]
    stopped = bool(_stopped(recording, contract))
    functional_checks = [
        ('query_not_sent', bool(recording.get('query', {}).get('sent'))),
        ('no_target', bool(recording.get('target_poses'))),
        ('no_approach_goal', bool(goals)),
        ('no_plan', not contract.require_plan or bool(recording.get('plan', {}).get('count'))),
        ('nav_not_succeeded', action or not contract.require_action_succeeded),
        ('not_stopped', stopped), ('gt_unresolved', bool(measurements)),
        ('outside_radius', any(item['within_radius'] for item in measurements)),
        ('no_same_instance_line_of_sight', bool(qualifying)),
    ]
    functional_stage = next((name for name, passed in functional_checks if not passed), 'SUCCESS')
    functional_success = functional_stage == 'SUCCESS'
    coverage = None
    if contact is not None and truth:
        coverage = contact.coverage(contract.contact_start_sim_sec, truth['stamp'],
                                    contract.contact_max_gap_sim_sec,
                                    contract.contact_edge_tolerance_sim_sec)
    forbidden = bool(coverage and coverage['forbidden_count'])
    contact_covered = bool(coverage and coverage['covered'])
    feet_verified = bool(contact and contact.scope == 'normal_feet_only')
    contact_verified = (contact_covered and not forbidden
                        and (feet_verified or not contract.require_normal_foot_contacts))
    geometry = geometry_evidence or {}
    geometry_verified = geometry.get('known_free_path_and_valid_footprint') is True
    geometry_pass = geometry_verified or not contract.require_known_free_path_and_valid_footprint
    safety = ('FAIL_CONTACT' if forbidden else
              'VERIFIED' if contact_verified and geometry_pass else 'UNVERIFIED')
    stage = functional_stage
    if functional_success:
        stage = ('contact' if forbidden else 'contact_unverified' if not contact_verified
                 else 'geometry_unverified' if not geometry_pass else 'SUCCESS')
    return {
        'functional_success': functional_success, 'functional_stage': functional_stage,
        'success': functional_success and safety == 'VERIFIED', 'stage': stage,
        'action_succeeded': bool(action), 'stop_passed': stopped,
        'goals_published': len(goals), 'target_published': bool(recording.get('target_poses')),
        'nearest_target_id': measurements[0]['instance_id'] if measurements else None,
        'base_to_target_footprint_xy_m': (
            measurements[0]['distance_xy_m'] if measurements else None),
        'selected_target_id': qualifying[0]['instance_id'] if qualifying else None,
        'same_instance_radius_and_los': bool(qualifying), 'targets': measurements,
        'safety': safety, 'contact': coverage,
        'contact_policy_verified': contact_verified,
        'known_free_path_and_valid_footprint_verified': geometry_verified,
        'occluder_models_skipped': list(skipped_occluders),
        'contract': asdict(contract), 'GT_used_for_prediction': False,
        'geometry_scope': 'registered visual surfaces; no implied collision/free-volume proof',
    }


def _model_world_pose(model):
    model_pose = model.findtext('pose')
    include_pose = model.findtext('include/pose')
    if not model_pose and not include_pose:
        return None
    if model_pose and include_pose:
        from semantic_mapping.offline.static_geometry import pose_matrix

        matrix = (pose_matrix([float(value) for value in model_pose.split()])
                  @ pose_matrix([float(value) for value in include_pose.split()]))
        rpy = Rotation.from_matrix(matrix[:3, :3]).as_euler('xyz')
        return [*matrix[:3, 3].tolist(), *rpy.tolist()]
    return [float(value) for value in (model_pose or include_pose).split()]


def load_world_geometry(case, target_class):
    """Load explicit visual GT; skipped occluders remain disclosed."""
    from semantic_mapping.offline.static_geometry import load_target_references

    target_color = case.get('target_color')
    eligible = {entry['id'] for entry in case['targets']
                if entry['class'] == target_class
                and (not target_color or entry.get('color') == target_color)}
    refs = {name: ref for name, ref in load_target_references(case).items()
            if name in eligible}
    world = ET.parse(case['world_path']).getroot().find('world')
    occluders, skipped = {}, []
    target_by_model = {entry['gazebo_model']: entry['id'] for entry in case['targets']}
    for model in world.findall('model'):
        name, uri = model.get('name'), model.findtext('include/uri')
        pose = _model_world_pose(model)
        if not uri or pose is None or pose[2] < -1.0:
            skipped.append(name)
            continue
        entry = {'id': name, 'class': 'occluder', 'asset': uri, 'gazebo_model': name,
                 'pose': pose}
        try:
            ref = load_target_references({
                'world_path': case['world_path'], 'targets': [entry]})[name]
        except (OSError, ValueError, AttributeError, TypeError, ET.ParseError):
            skipped.append(name)
            continue
        occluders[target_by_model.get(name, name)] = ref.triangles
    return refs, occluders, skipped

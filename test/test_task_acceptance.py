"""Independent acceptance is exercised through its actual evidence interface."""

from dataclasses import replace
import json
from types import SimpleNamespace

import numpy as np
import pytest

from semantic_mapping.gazebo.contact_evidence import ContactEvidence, read_contact_audit
from semantic_mapping.gazebo.task_acceptance import AcceptanceContract, evaluate_task


def reference(x, name='chair'):
    return SimpleNamespace(class_name='chair', instance_id=name, triangles=np.array([
        [[x, -.1, .05], [x, .1, .05], [x, 0., .3]]]))


def recording():
    return {'query': {'sent': True}, 'target_poses': [{}], 'goal_poses': [{}],
            'bridge_events': [{'event': 'ACCEPTED', 'sequence': 1, 'nav2_goal_id': 'g'},
                              {'event': 'SUCCEEDED', 'sequence': 1, 'nav2_goal_id': 'g'}],
            'final_robot': {'truth': {'stamp': 1., 'position': [0., 0., 0.],
                                      'orientation': [0., 0., 0., 1.]}},
            'stop_observation': {'passed': True, 'observed_sim_sec': 5.,
                                 'max_displacement_xy_m': .01,
                                 'final_command': {'linear_x': 0., 'linear_y': 0., 'angular_z': 0.}}}


def test_distance_and_los_must_belong_to_same_instance():
    result = evaluate_task(recording(), {'near': reference(-.5), 'far': reference(3.)},
                           {}, AcceptanceContract())
    assert result['targets'][0]['within_radius']
    assert result['targets'][1]['los']
    assert not result['same_instance_radius_and_los']
    assert result['functional_stage'] == 'no_same_instance_line_of_sight'


def test_action_success_requires_matching_accepted_goal_and_observed_stop():
    rec = recording()
    rec['bridge_events'][1]['nav2_goal_id'] = 'unaccepted'
    result = evaluate_task(rec, {'chair': reference(1.)}, {}, AcceptanceContract())
    assert result['functional_stage'] == 'nav_not_succeeded'
    rec = recording()
    rec['stop_observation']['observed_sim_sec'] = 4.9
    assert evaluate_task(rec, {'chair': reference(1.)}, {}, AcceptanceContract())[
        'functional_stage'] == 'not_stopped'


def test_legacy_model_allowance_is_not_complete_safety_even_when_continuous(tmp_path):
    path = tmp_path / 'raw.log'
    path.write_text('S default\nG 0 0 0 0 0\nG 0 200000000 1 0 0\n'
                    'G 0 400000000 1 0 0\nG 0 600000000 1 0 0\n'
                    'G 0 800000000 1 0 0\nG 1 0 1 0 0\n')
    contact = read_contact_audit(path)
    result = evaluate_task(recording(), {'chair': reference(1.)}, {}, AcceptanceContract(), contact)
    assert result['functional_success'] and result['contact']['covered']
    assert result['safety'] == 'UNVERIFIED' and not result['success']
    assert result['contact']['scope'] == 'model_allowlist'


def test_coverage_checks_start_end_and_internal_gaps():
    assert not ContactEvidence((.8, 1.)).coverage(0., 1.)['covered']
    assert not ContactEvidence((0., .2)).coverage(0., 1.)['covered']
    assert not ContactEvidence((0., .2, 1., 1.2)).coverage(0., 1.2)['covered']
    assert ContactEvidence((0., .2, .4, .6, .8, 1.)).coverage(0., 1.)['covered']


def test_forbidden_contacts_fail_even_with_incomplete_coverage(tmp_path):
    path = tmp_path / 'raw.log'
    path.write_text('S default\nG 0 0 0 0 0\n'
                    'F 0 100000000 chair "go2::body::collision" "chair::link::collision" .01\n')
    result = evaluate_task(recording(), {'chair': reference(1.)}, {}, AcceptanceContract(),
                           read_contact_audit(path))
    assert result['functional_success'] and result['safety'] == 'FAIL_CONTACT'
    assert result['stage'] == 'contact'


def test_full_acceptance_needs_both_contact_policy_and_geometry_evidence():
    contact = ContactEvidence((0., .2, .4, .6, .8, 1.), scope='normal_feet_only')
    result = evaluate_task(recording(), {'chair': reference(1.)}, {}, AcceptanceContract(), contact)
    assert result['stage'] == 'geometry_unverified' and not result['success']
    result = evaluate_task(recording(), {'chair': reference(1.)}, {}, AcceptanceContract(), contact,
                           geometry_evidence={'known_free_path_and_valid_footprint': True})
    assert result['success'] and result['safety'] == 'VERIFIED'


def test_explicit_model_only_contract_reports_its_actual_scope():
    contract = replace(AcceptanceContract(), require_normal_foot_contacts=False,
                       require_known_free_path_and_valid_footprint=False)
    contact = ContactEvidence((0., .2, .4, .6, .8, 1.))
    result = evaluate_task(recording(), {'chair': reference(1.)}, {}, contract, contact)
    assert result['success']
    assert result['contract']['require_normal_foot_contacts'] is False
    assert result['contact']['scope'] == 'model_allowlist'


def test_recorded_target_class_must_match_the_explicit_contract(tmp_path):
    from semantic_mapping.offline.score_navigation_task import evaluate_run

    (tmp_path / 'result.json').write_text(json.dumps(
        {'case': {'expected': 'navigation_success', 'target_class': 'table'}}))
    with pytest.raises(ValueError, match='target_class'):
        evaluate_run(tmp_path, {'target_class': 'chair'})


def test_load_world_geometry_reads_include_pose_and_skips_void_models(tmp_path):
    from semantic_mapping.gazebo.task_acceptance import load_world_geometry

    world = tmp_path / 'worlds' / 'hospital.world'
    world.parent.mkdir(parents=True)
    mesh_dir = tmp_path / 'fuel_models' / 'Chair' / 'meshes'
    mesh_dir.mkdir(parents=True)
    (mesh_dir / 'Chair.obj').write_text('v 0 0 0\nv 0.5 0 0\nv 0 0.5 0.8\nf 1 2 3\n')
    (tmp_path / 'fuel_models' / 'Chair' / 'model.sdf').write_text(
        '<sdf><model name="Chair"><link name="body"><visual name="v"><geometry><mesh>'
        '<uri>model://Chair/meshes/Chair.obj</uri>'
        '</mesh></geometry></visual></link></model></sdf>')
    world.write_text(
        '<sdf><world name="w">'
        '<model name="Chair_1"><include><uri>model://Chair</uri>'
        '<pose>2 3 0 0 0 0</pose></include></model>'
        '<model name="VoidChair"><include><uri>model://Chair</uri>'
        '<pose>0 0 -757769000 0 0 0</pose></include></model>'
        '</world></sdf>')
    case = {'world_path': str(world),
            'targets': [{'id': 'Chair_1', 'class': 'chair', 'asset': 'model://Chair',
                         'gazebo_model': 'Chair_1', 'pose': [2., 3., 0., 0., 0., 0.]}]}
    refs, occluders, skipped = load_world_geometry(case, 'chair')
    assert 'Chair_1' in refs and 'Chair_1' in occluders
    assert skipped == ['VoidChair']

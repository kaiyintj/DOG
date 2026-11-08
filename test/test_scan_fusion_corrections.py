"""Validate natural-error cohorts, new-source stability and sequence boundaries."""

import json

import numpy as np
import pytest

from semantic_mapping.offline.scan_fusion_corrections import (
    CorrectionTracker, METHODS, ProbabilityAverage, scan, tracker_summary,
)


def initial():
    """Give every method the same covered, initially wrong semantic prediction."""
    return {name: {'covered': True, 'prediction': 4, 'wrong': True,
                   'true_probability': .1} for name in METHODS}


def test_probability_controls_average_probabilities_and_respect_zero_reliability():
    frame = {'points': np.array([[.01, .01, .01]] * 2, dtype=np.float32),
             'reliability': np.array([0., 1.]), 'logits': np.array([[100., 0.], [0., 1.]])}
    plain = ProbabilityAverage(2, .1, [(0, 0, 0)])
    weighted = ProbabilityAverage(2, .1, [(0, 0, 0)], True)
    plain.update(frame)
    weighted.update(frame)
    expected = np.array([1., np.e]) / (1 + np.e)
    np.testing.assert_allclose(plain.get_probabilities((0, 0, 0)), ([1., 0.] + expected) / 2)
    np.testing.assert_allclose(weighted.get_probabilities((0, 0, 0)), expected)
    assert not weighted.covered((1, 0, 0))


def test_stable_correction_requires_first_plus_five_later_distinct_sources():
    tracker = CorrectionTracker(3, initial())
    correct_input = np.eye(8)[3]
    for index in range(5):
        assert tracker.observe(('camera', index), correct_input, dict.fromkeys(METHODS, 3))
    assert tracker.stable_at['current_fusion'] is None
    assert not tracker.observe(('camera', 0), correct_input, dict.fromkeys(METHODS, 4))
    assert tracker.sources == 5
    tracker.observe(('camera', 5), correct_input, dict.fromkeys(METHODS, 3))
    assert tracker.stable_at['current_fusion'] == 6
    assert tracker.sustained_input
    tracker.observe(('camera', 6), np.eye(8)[4], dict.fromkeys(METHODS, 4))
    classes = ['floor', 'wall', 'door', 'chair', 'table', 'shelf', 'bed', 'unknown']
    summary = tracker_summary({(0, 0, 0): tracker}, classes)
    assert summary['methods']['current_fusion']['stable_then_reverted'] == 1
    assert summary['methods']['current_fusion']['stable_correct_at_end'] == 0


def test_occasional_correct_input_is_not_a_sustained_clear_input_sequence():
    tracker = CorrectionTracker(3, initial())
    for index in range(8):
        probability = np.eye(8)[3 if index % 2 == 0 else 4]
        tracker.observe(('camera', index), probability, dict.fromkeys(METHODS, 3))
    assert tracker.eligible
    assert tracker.stable_at['current_fusion'] == 6
    assert tracker.max_correct_input_streak == 1
    assert not tracker.sustained_input


def test_common_error_cohort_preserves_distinct_method_denominators():
    state = initial()
    state['probability_average'] = {'covered': True, 'prediction': 3, 'wrong': False}
    tracker = CorrectionTracker(3, state)
    for index in range(6):
        tracker.observe(('camera', index), np.eye(8)[3], dict.fromkeys(METHODS, 3))
    classes = ['floor', 'wall', 'door', 'chair', 'table', 'shelf', 'bed', 'unknown']
    summary = tracker_summary({(0, 0, 0): tracker}, classes)
    assert summary['current_eligible'] == 1
    assert summary['common_eligible'] == 0
    assert summary['methods']['probability_average']['initial_wrong'] == 0


def make_trace(tmp_path):
    """Make an initial error, a real new-source correction and a later observation."""
    run_directory = tmp_path / 'run'
    trace = run_directory / 'fusion_trace'
    trace.mkdir(parents=True)
    parameters = {'ontology_profile': 'indoor7', 'num_classes': 8, 'voxel_size': .1,
                  'max_frame_evidence': 3., 'max_total_evidence': 200.,
                  'evidence_decay_reference_sec': .1}
    (trace / 'parameters.json').write_text(json.dumps(parameters))
    recording = {'motion_observation': {'checkpoints': [
        {'name': name, 'sim_sec': stamp} for name, stamp in (
            ('before_motion', .5), ('turn_back', 2.), ('return_stop', 3.), ('complete', 4.))]}}
    (run_directory / 'result.json').write_text(json.dumps({'recording': recording}))
    events = []
    for index, stamp in enumerate([1., 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 4.1]):
        logits = np.full((1, 8), -10., dtype=np.float32)
        logits[0, 4 if index == 0 else 3] = 10.
        name = f'frame_{index:06d}.npz'
        np.savez(trace / name, points=np.array([[.01, .01, .01]], dtype=np.float32),
                 reliability=np.array([.05 if index == 0 else 1.], dtype=np.float32),
                 logits=logits)
        events.append({'event': 'observation', 'file': name, 'processed_sim_sec': stamp,
                       'observation_ns': round(stamp * 1e9),
                       'source_id': ['camera', round(stamp * 1e9)]})
    (trace / 'events.jsonl').write_text('\n'.join(json.dumps(value) for value in events))
    reference = tmp_path / 'reference'
    reference.mkdir()
    np.savez(reference / 'reference_labels.npz', voxel_keys=np.array([[0, 0, 0]]),
             class_ids=np.array([3]), valid_mask=np.array([True]), world_from_odom=np.eye(4))
    metadata = {'input': str(run_directory), 'ontology_profile': 'indoor7', 'voxel_size': .1,
                'roi_world_xyz': [-1, -1, -1, 1, 1, 1], 'limitations': ['Geometry candidate']}
    (reference / 'reference_metadata.json').write_text(json.dumps(metadata))
    return run_directory, reference


def test_full_scan_keeps_phase_boundaries_and_geometric_readiness(tmp_path, monkeypatch):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path / 'matplotlib'))
    run_directory, reference = make_trace(tmp_path)
    result = scan(run_directory, reference, tmp_path / 'output')
    assert result['observations_replayed'] == 10
    assert result['primary']['common_eligible'] == 1
    assert result['primary']['common_sustained_input'] == 1
    assert result['primary']['methods']['current_fusion']['stable_correct_at_end'] == 1
    assert result['clear_hold']['current_initial_wrong'] == 0
    assert result['phase_frame_counts']['return_maneuver_frames'] == 8
    assert not result['formal_correction_experiment_ready']
    assert (tmp_path / 'output/correction_history.csv.gz').exists()
    assert (tmp_path / 'output/navigation_extension_candidates.csv').exists()
    with pytest.raises(ValueError, match='Existing scan outputs'):
        scan(run_directory, reference, tmp_path / 'output')


def test_reference_binding_prevents_using_another_recordings_map_grid(tmp_path):
    run_directory, reference = make_trace(tmp_path)
    path = reference / 'reference_metadata.json'
    metadata = json.loads(path.read_text())
    metadata['input'] = str(tmp_path / 'different_run')
    path.write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match='different recorded map frame'):
        scan(run_directory, reference, tmp_path / 'output')

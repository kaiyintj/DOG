"""Check a one-formula control, paired denominators and diagnostic evidence accounting."""

import json

import numpy as np
import pytest

from semantic_mapping.offline.fusion_correction_ablation import (
    METHODS, OldQualityBudgetMap, Recovery, advance_alpha, map_snapshot, run_ablation,
    stationary_projection,
)
from semantic_mapping.runtime.voxel_map import VoxelMap


def test_old_budget_changes_only_dense_quality_while_preserving_source_and_gap_rules():
    maps = [cls(K=2, evidence_decay=1.) for cls in (VoxelMap, OldQualityBudgetMap)]
    points = np.full((10, 3), .01, dtype=np.float32)
    reliability = np.full(10, .2, dtype=np.float32)
    logits = np.tile([2., -1.], (10, 1))
    for index, voxel_map in enumerate(maps):
        voxel_map.update(points, reliability, logits, timestamp_sec=1., source_id=('c', 10**9))
        effective, probability = voxel_map.last_effective_updates[(0, 0, 0)]
        assert effective == pytest.approx(.6 if index == 0 else 2.)
        np.testing.assert_allclose(probability, VoxelMap.softmax([2., -1.]))
        before = voxel_map.voxels[(0, 0, 0)]['alpha'].copy()
        voxel_map.update(points, reliability, logits, timestamp_sec=60., source_id=('c', 10**9))
        assert not voxel_map.last_effective_updates
        np.testing.assert_array_equal(before, voxel_map.voxels[(0, 0, 0)]['alpha'])
        voxel_map.update(points, reliability, logits, timestamp_sec=61., source_id=('c', 61*10**9))
        assert voxel_map.last_effective_updates[(0, 0, 0)][0] == pytest.approx(effective)
    sparse = np.full((2, 3), .31)
    for voxel_map in maps:
        voxel_map.update(sparse, [.1, .7], [[2., 0.], [0., 2.]],
                         timestamp_sec=62., source_id=('c', 62*10**9))
    np.testing.assert_array_equal(maps[0].voxels[(3, 3, 3)]['alpha'],
                                  maps[1].voxels[(3, 3, 3)]['alpha'])


def test_evidence_decomposition_matches_real_float32_update_through_cap():
    voxel_map = VoxelMap(K=2, evidence_decay=1., max_total_evidence=10.)
    point = np.full((1, 3), .01)
    prior = np.ones(2, dtype=np.float32)
    components = np.zeros(2)
    cap_seen = False
    for index in range(40):
        logits = np.array([2., -1.]) if index < 12 else np.array([-1., 2.])
        before = voxel_map.voxels.get((0, 0, 0), {}).get('alpha', prior).copy()
        voxel_map.update(point, [.8], logits, timestamp_sec=index + 1.,
                         source_id=('c', (index + 1) * 10**9))
        effective, probability = voxel_map.last_effective_updates[(0, 0, 0)]
        predicted, scale = advance_alpha(before, effective * probability, 1., 10.)
        actual = voxel_map.voxels[(0, 0, 0)]['alpha']
        np.testing.assert_array_equal(predicted, actual)
        components = (components + effective * probability) * scale
        np.testing.assert_allclose(1. + components, actual, atol=3e-6)
        cap_seen |= scale < 1.
    assert cap_seen


def test_recovery_rejects_duplicate_sources_and_tracks_reverted_stability():
    tracker = Recovery(1)
    for index in range(6):
        tracker.observe(('c', index), np.array([.1, .9]), 1, float(index))
    assert tracker.first_correct == 1
    assert tracker.first_stable == 6
    assert tracker.stable_at_end
    tracker.observe(('c', 0), np.array([.9, .1]), 0, 10.)
    assert tracker.stable_at_end
    tracker.observe(('c', 7), np.array([.9, .1]), 0, 11.)
    tracker.observe(('c', 8), np.array([.1, .9]), 1, 12.)
    assert tracker.reverted
    assert not tracker.stable_at_end
    assert tracker.max_input_streak == 6


def test_uncovered_voxel_is_not_a_correct_uniform_prior():
    maps = {METHODS[0]: VoxelMap(K=2), METHODS[1]: OldQualityBudgetMap(K=2)}
    values = map_snapshot(maps, {(0, 0, 0): 0})
    assert values['paired_common_covered']['count'] == 0
    for method in METHODS:
        assert values[method]['correct'] == 0
        assert values[method]['uncovered'] == 1
        assert values[method]['agreement_on_covered'] is None


def test_stationary_continuation_matches_actual_update_count_and_preserves_noncorrection():
    start = np.array([8., 2.], dtype=np.float32)
    delta = np.array([.05, .95])
    projected, rows = stationary_projection(start, delta, 1., 10., 1, limit=50)
    voxel_map = VoxelMap(K=2, evidence_decay=1., max_total_evidence=10.)
    voxel = voxel_map._new_voxel((0, 0, 0), None, timestamp_sec=0.)
    voxel['alpha'] = start.copy()
    voxel_map.voxels[(0, 0, 0)] = voxel
    tracker = Recovery(1)
    for index in range(1, 51):
        voxel_map.update([[.01, .01, .01]], [1.], np.log(delta),
                         timestamp_sec=float(index), source_id=('c', index*10**9))
        probability = voxel_map.get_probabilities((0, 0, 0))
        tracker.observe(('c', index), delta, int(np.argmax(probability)), float(index))
        assert rows[index]['reference_probability'] == pytest.approx(probability[1], abs=2e-7)
    assert projected['first_correct_additional_updates'] == tracker.first_correct
    assert projected['stable_additional_updates'] == tracker.first_stable
    impossible, _ = stationary_projection(start, np.array([.95, .05]), 1., 10., 1, limit=50)
    assert impossible['censored_at_limit']
    assert impossible['stable_additional_updates'] is None


def make_recording(tmp_path):
    run = tmp_path / 'run'
    trace = run / 'fusion_trace'
    trace.mkdir(parents=True)
    parameters = {'ontology_profile': 'indoor7', 'num_classes': 8, 'voxel_size': .1,
                  'max_frame_evidence': 3., 'max_total_evidence': 200., 'evidence_decay': 1.,
                  'evidence_decay_reference_sec': .1}
    (trace / 'parameters.json').write_text(json.dumps(parameters))
    checkpoints = [{'name': name, 'sim_sec': stamp} for name, stamp in (
        ('turn_back', 2.), ('return_stop', 3.), ('complete', 4.))]
    (run / 'result.json').write_text(json.dumps({
        'recording': {'motion_observation': {'checkpoints': checkpoints}}}))
    events = []
    for index, stamp in enumerate([1., 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7, 2.8, 4.1]):
        logits = np.full((10, 8), -10., dtype=np.float32)
        logits[:, 4 if index == 0 else 3] = 10.
        name = f'frame_{index:06d}.npz'
        np.savez(trace / name, points=np.full((10, 3), .01, dtype=np.float32),
                 reliability=np.full(10, .05 if index == 0 else .9, dtype=np.float32),
                 logits=logits)
        events.append({'event': 'observation', 'file': name, 'processed_sim_sec': stamp,
                       'observation_ns': round(stamp * 1e9),
                       'source_id': ['camera', round(stamp * 1e9)]})
    events.append({'event': 'prune', 'now_sec': 4.2, 'processed_sim_sec': 4.2, 'center': None})
    (trace / 'events.jsonl').write_text('\n'.join(json.dumps(v) for v in events))
    reference = tmp_path / 'reference'
    reference.mkdir()
    np.savez(reference / 'reference_labels.npz', voxel_keys=np.array([[0, 0, 0], [1, 0, 0]]),
             class_ids=np.array([3, 0]), valid_mask=np.array([True, True]))
    (reference / 'reference_metadata.json').write_text(json.dumps({
        'input': str(run), 'ontology_profile': 'indoor7', 'voxel_size': .1}))
    return run, reference


def test_full_replay_keeps_all_frames_and_uncovered_denominators(tmp_path, monkeypatch):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path / 'matplotlib'))
    run, reference = make_recording(tmp_path)
    result = run_ablation(run, reference, tmp_path / 'output', (0, 0, 0))
    assert result['observations_replayed'] == 10
    assert result['prune_events_replayed'] == 1
    assert result['checks']['paired_positive_update_mismatches'] == 0
    assert result['checks']['max_evidence_reconstruction_error'] < 1e-4
    assert result['recovery']['primary']['common_eligible'] == 1
    for method in METHODS:
        assert result['snapshots']['history_end'][method]['wrong_covered'] == 1
        assert result['snapshots']['history_end'][method]['uncovered'] == 1
        assert result['snapshots']['primary_end'][method]['agreement_on_fixed_reference'] == .5
        assert result['recovery']['primary'][method]['common_eligible_stable_at_end'] == 1
        assert result['diagnostic_voxel']['methods'][method]['actual_later_updates'] == 9
    assert not result['strict_semantic_gt_ready']
    assert (tmp_path / 'output/hypothetical_continuation.png').exists()
    with pytest.raises(ValueError, match='empty output'):
        run_ablation(run, reference, tmp_path / 'output', (0, 0, 0))


def test_wrong_reference_and_changed_decay_are_rejected_before_output(tmp_path):
    run, reference = make_recording(tmp_path)
    parameters = run / 'fusion_trace/parameters.json'
    values = json.loads(parameters.read_text())
    values['evidence_decay'] = .995
    parameters.write_text(json.dumps(values))
    with pytest.raises(ValueError, match='no-decay'):
        run_ablation(run, reference, tmp_path / 'output', (0, 0, 0))
    assert not (tmp_path / 'output').exists()
    metadata = reference / 'reference_metadata.json'
    values = json.loads(metadata.read_text())
    values['input'] = '/another/run'
    metadata.write_text(json.dumps(values))
    with pytest.raises(ValueError, match='another recording'):
        run_ablation(run, reference, tmp_path / 'output', (0, 0, 0))

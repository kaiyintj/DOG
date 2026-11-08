"""Verify source-aware baselines, matched pressure schedules and retained failures."""

import json

import numpy as np
import pytest

from semantic_mapping.offline.fusion_feasibility_benchmark import (
    QualityFrameAverageMap, SourceFrameAverageMap, auc_score, benchmark, controlled_trial,
    find_cases, stress_summary,
)


def observation(index, label, quality=.3, count=20):
    logits = np.full((count, 8), -8., dtype=np.float32)
    logits[:, label] = 8.
    return {'event': {'event': 'observation', 'file': f'frame_{index:06d}.npz',
                      'processed_sim_sec': float(index + 1),
                      'observation_ns': (index + 1)*10**9,
                      'source_id': ['camera', (index + 1)*10**9]},
            'frame': {'points': np.full((count, 3), .01, dtype=np.float32),
                      'reliability': np.full(count, quality, dtype=np.float32), 'logits': logits},
            'input_correct': label == 3}


def test_source_frame_averages_share_input_distribution_and_deduplicate():
    maps = [SourceFrameAverageMap(K=2, evidence_decay=1.),
            QualityFrameAverageMap(K=2, evidence_decay=1.)]
    for voxel_map in maps:
        voxel_map.update([[.01, .01, .01]], [.2], [3., 0.],
                         timestamp_sec=1., source_id=('c', 10**9))
        voxel_map.update([[.01, .01, .01]], [.8], [0., 3.],
                         timestamp_sec=2., source_id=('c', 2*10**9))
    first, second = [np.exp(p)/np.exp(p).sum() for p in ([3., 0.], [0., 3.])]
    np.testing.assert_allclose(maps[0].get_probabilities((0, 0, 0)), (first+second)/2, atol=1e-6)
    np.testing.assert_allclose(maps[1].get_probabilities((0, 0, 0)),
                               .2*first+.8*second, atol=1e-6)
    for voxel_map in maps:
        previous = voxel_map.get_probabilities((0, 0, 0)).copy()
        voxel_map.update([[.01, .01, .01]], [.8], [0., 3.],
                         timestamp_sec=3., source_id=('c', 2*10**9))
        assert not voxel_map.last_effective_updates
        np.testing.assert_array_equal(previous, voxel_map.get_probabilities((0, 0, 0)))


def test_quality_auc_handles_ties_missing_classes_and_reversed_ordering():
    assert auc_score([.1, .1, .9, .9], [False, True, False, True]) == .5
    assert auc_score([.1, .2, .8, .9], [False, False, True, True]) == 1.
    assert auc_score([.1, .2, .8, .9], [True, True, False, False]) == 0.
    assert auc_score([.1, .2], [True, True]) is None


def case():
    return {'key': (0, 0, 0), 'label': 3, 'direction': 'correct_to_wrong',
            'prefix': [observation(i, 3, .8) for i in range(3)],
            'second': observation(3, 7, .3),
            'suffix': [observation(i, 3, .8) for i in range(4, 11)]}


def test_duplicate_pressure_preserves_source_identity_and_does_not_change_followup_count():
    values = case()
    p = {'num_classes': 8, 'voxel_size': .1}
    once, _ = controlled_trial(values, p, repeat=1)
    ten, _ = controlled_trial(values, p, repeat=10)
    once, ten = [{r['method']: r for r in rows} for rows in (once, ten)]
    assert once['full']['second_injected'] == pytest.approx(ten['full']['second_injected'])
    assert ten['no_source_identity']['second_injected'] == pytest.approx(
        10*once['no_source_identity']['second_injected'])
    assert once['full']['later_available_sources'] == ten['full']['later_available_sources'] == 7
    assert once['full']['effective_distinct_sources_including_second'] == 8
    assert ten['no_source_identity']['effective_distinct_sources_including_second'] == 8
    assert once['full']['stable_at_end']


def test_gap_pressure_uses_one_budget_in_full_and_exposes_unbounded_interval():
    rows, _ = controlled_trial(case(), {'num_classes': 8, 'voxel_size': .1}, gap=30.)
    values = {r['method']: r for r in rows}
    assert values['unbounded_interval']['second_injected'] == pytest.approx(
        300*values['full']['second_injected'])
    assert values['full']['initial_correct']
    assert not values['unbounded_interval']['second_correct']


def test_zero_quality_subset_is_retained_without_fabricating_a_second_update():
    values = case()
    values['second']['frame']['reliability'][:] = 0.
    rows, _ = controlled_trial(values, {'num_classes': 8, 'voxel_size': .1}, fraction=.25)
    for row in rows:
        assert row['second_injected'] == 0.
        assert row['second_input_matches_reference'] is None
        assert row['effective_distinct_sources_including_second'] == 7


def test_selection_uses_input_transitions_and_failure_denominators_remain():
    values = [observation(i, 3 if i < 3 or i >= 6 else 7) for i in range(9)]
    specification = {'warmup_sources': 3, 'followup_limit': 2,
                     'seed': 5, 'cases_per_class_per_direction': 1}
    cases, counts = find_cases({(0, 0, 0): values}, {(0, 0, 0): 3}, specification)
    assert len(cases) == 2
    assert {c['direction'] for c in cases} == {'correct_to_wrong', 'wrong_to_correct'}
    assert all(len(c['prefix']) == 3 and len(c['suffix']) == 2 for c in cases)
    rows, _ = controlled_trial(cases[0], {'num_classes': 8, 'voxel_size': .1})
    rows = [{**r, 'family': 'duplicates', 'level': 1., 'direction': cases[0]['direction']}
            for r in rows]
    summary = stress_summary(rows)
    assert all(r['cases'] == 1 and r['insufficient_distinct_sources'] == 1 for r in summary)
    assert all(r['stable_at_end'] == 0 for r in summary)
    assert counts['3_correct_to_wrong']['available'] == 1


def test_full_benchmark_marks_single_record_limit(tmp_path, monkeypatch):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path/'matplotlib'))
    run, reference = tmp_path/'run', tmp_path/'reference'
    trace = run/'fusion_trace'
    trace.mkdir(parents=True)
    reference.mkdir()
    parameters = {'ontology_profile': 'indoor7', 'num_classes': 8,
                  'voxel_size': .1, 'evidence_decay': 1.}
    (trace/'parameters.json').write_text(json.dumps(parameters))
    values = [observation(i, 3 if i < 3 or i >= 6 else 7) for i in range(14)]
    for value in values:
        np.savez(trace/value['event']['file'], **value['frame'])
    (trace/'events.jsonl').write_text('\n'.join(json.dumps(v['event']) for v in values))
    checkpoints = [{'name': name, 'sim_sec': stamp} for name, stamp in (
        ('turn_back', 3.5), ('return_stop', 6.5), ('complete', 8.5))]
    (run/'result.json').write_text(json.dumps({'recording': {
        'motion_observation': {'checkpoints': checkpoints}}}))
    np.savez(reference/'reference_labels.npz', voxel_keys=np.array([[0, 0, 0], [1, 0, 0]]),
             class_ids=np.array([3, 4]), valid_mask=np.array([True, True]),
             mean_surface_distance_m=np.array([.005, .02]))
    metadata = {'input': str(run), 'ontology_profile': 'indoor7', 'voxel_size': .1,
                'excluded_voxels': 2}
    (reference/'reference_metadata.json').write_text(json.dumps(metadata))
    specification = {'warmup_sources': 3, 'followup_limit': 24, 'seed': 5,
                     'cases_per_class_per_direction': 1, 'duplicate_counts': [1, 3],
                     'gap_seconds': [.2, 5.], 'point_fractions': [.5, 1.],
                     'quality_bin_edges': [0., .3, .7, 1.],
                     'reference_distance_subsets_m': [.01, .02]}
    spec = tmp_path/'spec.json'
    spec.write_text(json.dumps(specification))
    output = tmp_path/'output'
    result = benchmark(run, reference, output, spec)
    assert result['observations'] == 14
    assert result['controlled_case_count'] == 2
    assert len(result['natural_snapshots']['end']) == 6
    assert all(r['reference'] == 2 and r['covered'] == 1
               for r in result['natural_snapshots']['end'].values())
    assert not result['strict_semantic_gt']
    assert result['independent_recordings'] == 1
    assert (output/'stress_trials.csv.gz').exists()
    assert (output/'feasibility_curves.png').exists()
    with pytest.raises(ValueError, match='empty output'):
        benchmark(run, reference, output, spec)

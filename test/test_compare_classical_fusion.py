"""Check classical equations and matched replay across real runtime boundaries."""

import json

import numpy as np
import pytest

from semantic_mapping.offline.compare_classical_fusion import (
    ClassicalPool, compare, evaluate, replay,
)
from semantic_mapping.offline.fusion_feasibility_benchmark import (
    QualityFrameAverageMap, SourceFrameAverageMap,
)
from semantic_mapping.offline.fusion_mechanism_probe import make_map
from semantic_mapping.offline.validate_quality_budget import metrics
from semantic_mapping.runtime.semantic_profile import open_profile


def test_classical_rules_match_closed_form_and_quality_weighting():
    pool = ClassicalPool(1, 2)
    a, b = np.array([.8, .2]), np.array([.3, .7])
    pool.observe(0, a, .2)
    pool.observe(0, b, .8)
    expected = {
        'histogram': [.5, .5], 'arithmetic': (a + b) / 2,
        'quality_weighted': .2 * a + .8 * b,
        'rbu': a * b / (a * b).sum(),
        'geometric': np.sqrt(a * b) / np.sqrt(a * b).sum(),
    }
    for method, value in expected.items():
        np.testing.assert_allclose(pool.probabilities(method)[0], value, atol=1e-12)


def test_rbu_concentrates_while_geometric_mean_preserves_repeated_likelihood():
    pool = ClassicalPool(1, 2)
    for _ in range(1000):
        pool.observe(0, [.8, .2], 1.)
    assert pool.probabilities('rbu')[0, 0] > .999999
    np.testing.assert_allclose(pool.probabilities('geometric')[0], [.8, .2], atol=1e-12)
    pool.reset([0])
    for m in ('histogram', 'arithmetic', 'quality_weighted', 'rbu', 'geometric'):
        np.testing.assert_allclose(pool.probabilities(m), [[.5, .5]])


def test_zero_likelihoods_are_finite_and_vote_nll_uses_declared_floor():
    pool = ClassicalPool(1, 2)
    pool.observe(0, [1., 0.], 1.)
    pool.observe(0, [0., 1.], 1.)
    for m in ('rbu', 'geometric'):
        np.testing.assert_allclose(pool.probabilities(m), [[.5, .5]])
    value = evaluate(np.array([[1., 0.]]), np.array([True]), np.array([1]), ['a', 'b'])
    assert value['reference_NLL_on_covered'] == pytest.approx(-np.log(1e-12))
    assert value['wrong_max_probability_at_least_0_7'] == 1


def test_empty_coverage_is_not_reported_as_perfect_accuracy():
    value = evaluate(np.array([[.5, .5]]), np.array([False]), np.array([1]), ['a', 'b'])
    assert value['reference'] == 1
    assert value['covered'] == 0
    assert value['agreement_on_covered'] is None
    assert value['reference_NLL_on_covered'] is None


def fixture_recording(root, prune=False):
    trace, comparison = root / 'fusion_trace', root / 'comparison'
    trace.mkdir(parents=True)
    comparison.mkdir()
    params = {'ontology_profile': 'indoor7', 'num_classes': 8, 'voxel_size': .1,
              'max_frame_evidence': 3., 'evidence_prior': 1., 'evidence_strength': 1.,
              'evidence_decay': 1., 'max_total_evidence': 200.,
              'dynamic_voxel_ttl_sec': 0., 'voxel_ttl_sec': 0.,
              'voxel_prune_radius_m': 30., 'voxel_max_count': 250000}
    (trace / 'parameters.json').write_text(json.dumps(params))
    profile = open_profile('indoor7')
    labels = {(0, 0, 0): 3, (10, 0, 0): 4}
    np.savez(comparison / 'reference_labels.npz', voxel_keys=np.array(list(labels)),
             class_ids=np.array(list(labels.values())), valid_mask=np.array([True, True]))
    maps = {'full': make_map(params), 'source_frame_average': make_map(params, SourceFrameAverageMap),
            'quality_frame_average': make_map(params, QualityFrameAverageMap)}
    events = []

    def observe(t, label, *, source=None, capture=None):
        p = np.full(8, .01 / 7)
        p[label] = .99
        frame = {'points': np.full((5, 3), .01, dtype=np.float32),
                 'reliability': np.full(5, .4, dtype=np.float32),
                 'logits': np.tile(np.log(p), (5, 1)).astype(np.float32)}
        event = {'event': 'observation', 'file': f'frame_{len(events):06d}.npz',
                 'processed_sim_sec': t, 'observation_ns': int((t if capture is None else capture) * 1e9),
                 'source_id': ['camera', int((t if source is None else source) * 1e9)]}
        np.savez(trace / event['file'], **frame)
        for vm in maps.values():
            vm.update(**frame, timestamp_sec=event['observation_ns'] / 1e9,
                      source_id=tuple(event['source_id']))
        events.append(event)

    observe(2., 3)
    observe(35., 1)
    observe(36., 1)
    observe(56., 1)
    observe(61., 3)
    observe(62., 3, source=59., capture=59.)  # delayed input is not a recovery source
    for t in range(63, 75):
        observe(float(t), 3)
        if t == 64:
            observe(64.5, 3, source=64.)  # repeated image is not a new source
        if prune and t == 67:
            event = {'event': 'prune', 'processed_sim_sec': 67.5, 'now_sec': 67.5,
                     'center': [1000., 0., 0.]}
            for vm in maps.values():
                vm.prune(67.5, center=event['center'], max_distance_m=30., max_count=250000)
            events.append(event)
    (trace / 'events.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    for name, value in [('validation_status.json', {'status': 'completed'}),
                        ('validation_checks.json', {'passed': True})]:
        (comparison / name).write_text(json.dumps(value))
    phases = [{'phase': p, 'sim_sec': t} for p, t in zip(
        ['clear_1', 'transition_to_oblique', 'oblique', 'transition_to_clear', 'clear_2', 'end'],
        [1., 31., 35., 55., 60., 150.])]
    summary = {'primary_window': [1., 150.], 'phases': phases,
               'frames': sum(e['event'] == 'observation' for e in events),
               'reference': {'valid_candidate_voxels': 2},
               'snapshots': {'primary_end': {m: metrics(vm, labels, profile.classes)
                                           for m, vm in maps.items()}}}
    (comparison / 'validation_summary.json').write_text(json.dumps(summary))
    return root


@pytest.mark.parametrize('prune', [False, True])
def test_replay_matches_existing_methods_and_tracks_same_voxel_sources(tmp_path, prune):
    result, rows, _, arrays = replay(fixture_recording(tmp_path / 'run', prune))
    assert all(result['checks'].values())
    assert arrays['covered'].tolist() == [True, False]
    assert result['delayed_pre_recovery_frames_not_counted_as_new'] == 1
    selected = [r for r in rows if r['method'] == 'full' and r['class'] == 'chair'][0]
    assert selected['initially_correct_before_perturbation']
    assert selected['initial_wrong']
    assert selected['distinct_sources'] == 13  # delayed and repeated sources excluded
    assert selected['correct_sources'] == 13
    assert selected['stable_at_end']
    pair = result['natural_pollution_paired']['arithmetic']
    assert pair['common_initial_correct'] == 1
    assert pair['full']['ever_wrong'] == pair['arithmetic']['ever_wrong'] == 1
    np.testing.assert_array_equal(arrays['rbu'].argmax(axis=1), arrays['geometric'].argmax(axis=1))


def test_changed_original_result_is_detected(tmp_path):
    run = fixture_recording(tmp_path / 'run')
    path = run / 'comparison/validation_summary.json'
    value = json.loads(path.read_text())
    value['snapshots']['primary_end']['full']['correct'] = 500
    path.write_text(json.dumps(value))
    with pytest.raises(ValueError, match='consistency failed'):
        replay(run)


def test_existing_output_is_preserved(tmp_path):
    output = tmp_path / 'results'
    output.mkdir()
    (output / 'README.md').write_text('existing')
    with pytest.raises(ValueError, match='existing results are preserved'):
        compare([], output)
    assert (output / 'README.md').read_text() == 'existing'

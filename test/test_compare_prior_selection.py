"""Check concentration controls and selection fairness across runtime replay."""

from itertools import permutations
import json

import numpy as np
import pytest

from semantic_mapping.offline.compare_classical_fusion import replay
from semantic_mapping.offline.compare_prior_selection import (
    analyze_record, compare, prior_readouts, replay_concentration, selective_curve, threshold_metrics,
)
from test_compare_classical_fusion import fixture_recording


def test_prior_control_matches_mass_without_copying_full_class_decision():
    alpha = np.array([[7., 2., 1.], [1., 1., 1.]])
    probability, mass, matched = prior_readouts(alpha, 1., np.array([[.1, .8, .1], [.1, .8, .1]]))
    np.testing.assert_allclose(mass, [7., 0.])
    np.testing.assert_allclose(matched.sum(axis=1), alpha.sum(axis=1))
    np.testing.assert_allclose(probability['arithmetic_matched'][0], [.17, .66, .17])
    assert probability['full'][0].argmax() == 0
    assert probability['arithmetic_matched'][0].argmax() == 1
    np.testing.assert_allclose(probability['full_evidence'][0], [6. / 7., 1. / 7., 0.])
    np.testing.assert_allclose(probability['arithmetic_matched'][1], [1. / 3.] * 3)


def test_selection_ties_equal_average_of_all_possible_retention_orders():
    scores = [.9, .5, .5, .5, .1]
    options = [[True, *middle, False] for middle in permutations([True, False, False])]
    expected = np.mean([np.cumsum(np.logical_not(labels)) / np.arange(1, 6) for labels in options], axis=0)
    for labels in options:
        rows = selective_curve(scores, labels)
        np.testing.assert_allclose([r['risk'] for r in rows], expected)
        assert rows[1]['boundary_tie_size'] == 3
        assert rows[1]['tie_risk_min'] == 0.
        assert rows[1]['tie_risk_max'] == .5
    for labels in permutations([True, True, False, False]):
        np.testing.assert_allclose([r['risk'] for r in selective_curve([1.] * 4, labels)], [.5] * 4)


def test_selection_retains_same_number_and_reports_correct_recall():
    rows = selective_curve([.9, .8, .2, .1], [True, True, False, False])
    np.testing.assert_allclose([r['risk'] for r in rows], [0., 0., 1. / 3., .5])
    assert rows[1]['retained'] == 2
    assert rows[1]['correct_retention'] == 1.
    assert rows[1]['expected_correct'] == 2.
    assert selective_curve([], []) == []


def test_fixed_thresholds_do_not_mix_wrong_and_correct_denominators():
    row, empty = threshold_metrics([.9, .8, .6, .5], [True, False, True, False], [.7, .95])
    assert row['selected'] == 2
    assert row['selected_correct'] == row['selected_wrong'] == 1
    assert row['correct_retention'] == row['wrong_retention'] == .5
    assert row['wrong_fraction_of_all'] == .25
    assert row['selected_risk'] == .5
    assert empty['selected_risk'] is None
    assert empty['correct_retention'] == 0.


def archive_fixture(tmp_path, prune):
    run = fixture_recording(tmp_path / 'run', prune)
    result, _, _, arrays = replay(run)
    archive = tmp_path / 'archive'
    archive.mkdir()
    (archive / 'summary.json').write_text(json.dumps(result))
    np.savez_compressed(archive / 'final_probabilities.npz', **arrays)
    return run, archive


@pytest.mark.parametrize('prune', [False, True])
def test_actual_map_replay_recovers_concentration_and_preserves_shared_sources(tmp_path, prune):
    run, archive = archive_fixture(tmp_path, prune)
    result, arrays = replay_concentration(run, archive)
    assert all(result['checks'].values())
    assert arrays['covered'].tolist() == [True, False]
    assert arrays['accepted_source_count'][0] == (7 if prune else 18)
    np.testing.assert_allclose(arrays['arithmetic_matched_alpha'].sum(axis=1), arrays['alpha'].sum(axis=1))
    curve, selection, thresholds = analyze_record(result, arrays)
    assert len(curve) == 4  # one covered voxel, not two reference voxels
    assert all(row['retained'] == 1 for row in selection)
    assert result['metrics']['full']['correctness_AUROC'] is None
    assert len(thresholds) == 12


def test_replay_rejects_changed_archived_probabilities(tmp_path):
    run, archive = archive_fixture(tmp_path, False)
    with np.load(archive / 'final_probabilities.npz') as stored:
        arrays = {k: stored[k].copy() for k in stored.files}
    arrays['full'][0] = np.full(8, 1. / 8.)
    np.savez_compressed(archive / 'final_probabilities.npz', **arrays)
    with pytest.raises(ValueError, match='Archive consistency failed'):
        replay_concentration(run, archive)


def test_existing_outputs_are_not_overwritten(tmp_path):
    output = tmp_path / 'output'
    output.mkdir()
    (output / 'README.md').write_text('preserve')
    with pytest.raises(ValueError, match='Existing results are preserved'):
        compare(tmp_path / 'unused_source', output)
    assert (output / 'README.md').read_text() == 'preserve'

"""Exercise real fusion calls, input transformations and offline probe outputs."""

import gzip
import json

import numpy as np
import pytest

from semantic_mapping.offline.fusion_mechanism_probe import (
    duplicate_probe, gap_probe, quality_probe, read_frame, run, subset,
)


@pytest.fixture
def parameters():
    """Use a small static map whose evidence cap is reached by gap controls."""
    return {'num_classes': 2, 'voxel_size': 0.1, 'max_frame_evidence': 3.0,
            'max_total_evidence': 20.0, 'evidence_decay_reference_sec': 0.1,
            'evidence_prior': 1.0, 'evidence_strength': 1.0,
            'max_observation_weight': 0.0}


def frame():
    """Return two occupied voxels with distinct, nonuniform semantic outputs."""
    points = np.array([[.01, .01, .01], [.21, .01, .01]], dtype=np.float32)
    return {'points': np.repeat(points, 20, axis=0),
            'reliability': np.repeat(np.array([.2, 1.], dtype=np.float32), 20),
            'logits': np.repeat(np.array([[4., 0.], [0., 4.]], dtype=np.float32), 20, axis=0)}


def event(index=0):
    """Retain realistic source/cloud skew and processing delay."""
    return {'event': 'observation', 'file': f'frame_{index:06d}.npz',
            'source_id': ['camera', 10_000_000_000 + index * 500_000_000],
            'observation_ns': 9_900_000_000 + index * 500_000_000,
            'processed_sim_sec': 10.2 + index * .5}


def test_quality_retains_quality_after_point_support_saturates(parameters):
    rows = quality_probe(frame(), event(), parameters, seed=4)
    low = [row for row in rows if row['voxel_x'] == 0]
    assert [row['points'] for row in low] == [5, 10, 20]
    assert [row['current_injected'] for row in low] == pytest.approx([.6, .6, .6])
    assert [row['old_budget'] for row in low] == pytest.approx([1., 2., 3.])
    assert all(row['budget_error'] < 1e-6 for row in rows)


def test_sampling_is_reproducible_and_keeps_logits_aligned(parameters):
    data = frame()
    data['reliability'] = np.linspace(0., 1., 40, dtype=np.float32)
    data['logits'] = np.column_stack((np.arange(40), -np.arange(40))).astype(np.float32)
    picked = subset(data, np.array([3, 21, 37]))
    np.testing.assert_array_equal(picked['logits'][:, 0], [3, 21, 37])
    np.testing.assert_array_equal(picked['reliability'], data['reliability'][[3, 21, 37]])
    first = quality_probe(data, event(), parameters, seed=32)
    assert first == quality_probe(data, event(), parameters, seed=32)
    assert first != quality_probe(data, event(), parameters, seed=33)


def test_duplicate_control_admits_projections_but_current_only_new_space(parameters):
    rows, coverage = duplicate_probe(frame(), event(), parameters)
    for row in rows:
        assert row['current_cumulative'] == pytest.approx(row['first_injected'])
        assert row['no_identity_cumulative'] == pytest.approx(
            row['repeats'] * row['first_injected'])
        if row['repeats'] > 1:
            assert row['current_last_injected'] == 0.
    assert coverage == {'expected': 1, 'accepted': 1}


def test_gap_shifts_clocks_together_and_measures_before_total_cap(parameters):
    before, after = event(), event(1)
    rows = gap_probe(frame(), before, frame(), after, parameters)
    for row in rows:
        assert row['current_ratio'] == pytest.approx(1.)
        assert row['unbounded_ratio'] == pytest.approx(row['gap_sec'] / .1)
        assert row['shifted_cloud_ns'] - row['shifted_source_ns'] == -100_000_000
        assert row['shifted_processed_sec'] - row['shifted_source_ns'] / 1e9 == pytest.approx(.2)
    largest = next(row for row in rows if row['gap_sec'] == 60 and row['voxel_x'] == 2)
    assert largest['unbounded_injected'] == pytest.approx(1800.)
    assert largest['unbounded_alpha_sum'] == pytest.approx(20.)
    assert after == event(1)
    with pytest.raises(ValueError, match='distinct'):
        gap_probe(frame(), before, frame(), before, parameters)


def test_probe_outputs_and_preserves_existing_results(tmp_path, monkeypatch, parameters):
    monkeypatch.setenv('MPLCONFIGDIR', str(tmp_path / 'matplotlib'))
    trace = tmp_path / 'input' / 'fusion_trace'
    trace.mkdir(parents=True)
    (trace / 'parameters.json').write_text(json.dumps(parameters))
    (trace / 'events.jsonl').write_text('\n'.join(json.dumps(event(i)) for i in range(3)))
    for index in range(3):
        np.savez(trace / event(index)['file'], **frame())
    original_events = (trace / 'events.jsonl').read_text()
    output = tmp_path / 'output'
    result = run(trace.parent, output, frames=2, seed=17)
    assert result['passed']
    assert result['selected_observation_indices'] == [0, 2]
    assert result['gap_pair_indices'] == [[0, 1]]
    assert len(result['quality']) == len(result['duplicates']) == len(result['gaps']) == 3
    assert json.loads((output / 'summary.json').read_text())['passed']
    assert (output / 'mechanism_curves.png').stat().st_size > 1000
    with gzip.open(output / 'quality.csv.gz', 'rt') as stream:
        assert len(stream.readlines()) == 13
    assert (trace / 'events.jsonl').read_text() == original_events
    with pytest.raises(ValueError, match='existing results'):
        run(trace.parent, output)


def test_invalid_input_stops_instead_of_silently_misaligning_points(tmp_path):
    data = frame()
    data['logits'] = data['logits'][:-1]
    np.savez(tmp_path / event()['file'], **data)
    with pytest.raises(ValueError, match='Invalid fusion arrays'):
        read_frame(tmp_path, event(), 2)

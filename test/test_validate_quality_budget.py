"""Regress the five reviewed evaluation failures at their supported call boundaries."""

from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from semantic_mapping.offline.prepare_fusion_reference import SurfaceIndex
from semantic_mapping.offline.report_quality_budget import markdown_report, render_completed, render_result
from semantic_mapping.offline.validate_quality_budget import (
    Validation, compensate_radial, metrics, recovery_summary, run_validation, write_json,
)
from semantic_mapping.runtime.voxel_map import VoxelMap


def test_empty_reference_and_uncovered_reference_return_undefined_losses():
    empty = VoxelMap(K=2)
    for labels in ({}, {(100, 0, 0): 1}):
        result = metrics(empty, labels, ('floor', 'chair'))
        assert result['reference'] == len(labels)
        assert result['covered'] == 0
        assert result['reference_NLL_on_covered'] is None
        assert result['reference_Brier_on_covered'] is None
        assert result['wrong_max_probability_at_least_0_7'] == 0
        assert result['wrong_mean_max_probability'] is None


def recovery_row(**changes):
    row = {
        'initial_wrong': True, 'initial_covered': True, 'eligible': True,
        'correct_recovery_inputs': 1, 'distinct_recovery_sources': 8,
        'final_correct': False, 'first_stable_source': 6,
        'stable_at_end': False, 'ever_reverted': True, 'max_correct_input_streak': 1,
    }
    return {**row, **changes}


def test_reverted_stability_is_excluded_from_final_stable_median_and_denominators_exposed():
    result = recovery_summary([recovery_row()])
    assert result['ever_stable'] == 1
    assert result['stable_at_end'] == 0
    assert result['median_first_stable_source_among_ever_stable'] == 6.
    assert result['median_first_stable_source_among_final_stable'] is None
    result = recovery_summary([
        recovery_row(),
        recovery_row(first_stable_source=12, stable_at_end=True, final_correct=True),
        recovery_row(eligible=False, correct_recovery_inputs=0,
                     distinct_recovery_sources=2, first_stable_source=None),
        recovery_row(initial_wrong=False, initial_covered=False, eligible=False,
                     distinct_recovery_sources=0, correct_recovery_inputs=0,
                     first_stable_source=None),
    ])
    assert result['reference_voxels'] == 4
    assert result['initially_wrong'] == 3
    assert result['initially_uncovered'] == 1
    assert result['eligible_initially_wrong'] == 2
    assert result['initially_wrong_no_correct_recovery_input'] == 1
    assert result['initially_wrong_insufficient_sources'] == 1
    assert result['median_first_stable_source_among_final_stable'] == 12.
    assert result['median_first_stable_source_among_ever_stable'] == 9.


def test_previous_success_directory_is_rejected_before_any_work(tmp_path):
    output = tmp_path / 'previous'
    output.mkdir()
    previous = {'passed': True}
    write_json(output / 'validation_checks.json', previous)
    calls = []
    validation = SimpleNamespace(output=output, run=tmp_path,
                                 prepare_reference=lambda: calls.append('overwritten'))
    with pytest.raises(ValueError, match='empty output'):
        run_validation(validation)
    assert not calls
    assert json.loads((output / 'validation_checks.json').read_text()) == previous


@pytest.mark.parametrize('error', [FileNotFoundError('missing recorded frame'), KeyboardInterrupt()])
def test_failed_or_interrupted_run_never_retains_a_passing_status(tmp_path, error):
    output = tmp_path / 'new'
    def reference():
        write_json(output / 'reference_metadata.json', {'this_run': True})
        return {}, {}
    def benchmark(*args):
        raise error
    validation = SimpleNamespace(output=output, run=tmp_path,
                                 prepare_reference=reference, benchmark=benchmark)
    with pytest.raises(type(error)):
        run_validation(validation)
    assert json.loads((output / 'validation_status.json').read_text())['status'] == 'failed'
    assert json.loads((output / 'validation_checks.json').read_text())['passed'] is False
    assert not (output / 'validation_summary.json').exists()
    # An explicitly failed run cannot be rendered even if a stray summary is present.
    write_json(output / 'validation_summary.json', {'old_summary': True})
    with pytest.raises(ValueError, match='completed validation'):
        render_completed(output)


def make_validation(tmp_path, label_present=True):
    run = tmp_path / 'run'
    trace = run / 'fusion_trace'
    trace.mkdir(parents=True)
    parameters = {
        'ontology_profile': 'indoor7', 'voxel_size': .1, 'num_classes': 8,
        'evidence_decay': 1., 'voxel_ttl_sec': 0., 'dynamic_voxel_ttl_sec': 0.,
        'voxel_prune_radius_m': 0., 'voxel_max_count': 0,
    }
    write_json(trace / 'parameters.json', parameters)
    events = []
    for i, stamp in enumerate((1.1, 5.1)):
        event = {'event': 'observation', 'file': f'frame_{i:06d}.npz',
                 'processed_sim_sec': stamp, 'observation_ns': round(stamp * 1e9),
                 'source_id': ['camera', round(stamp * 1e9)]}
        events.append(event)
        logits = np.full((1, 8), -5., dtype=np.float32)
        logits[0, 3] = 5.
        np.savez(trace / event['file'], points=np.array([[0., 0., .9]], dtype=np.float32),
                 sensor_points=np.array([[0., 0., .9]], dtype=np.float32), source_to_map=np.eye(4),
                 reliability=np.ones(1, dtype=np.float32), logits=logits)
    (trace / 'events.jsonl').write_text('\n'.join(json.dumps(e) for e in events))
    phases = [{'phase': phase, 'sim_sec': i + 1.} for i, phase in enumerate(
        ('clear_1', 'transition_to_oblique', 'oblique', 'transition_to_clear', 'clear_2', 'end'))]
    specification = json.loads((Path(__file__).resolve().parents[1]
                               / 'config/benchmark/fusion_feasibility.json').read_text())
    specification['reference_distance_subsets_m'] = [0.]
    validation = Validation(run, tmp_path / 'output', phases, [-1., -1., .8, 1., 1., 1.2], specification)
    labels = {(0, 0, 9): 3} if label_present else {}
    return validation, labels


def fake_reference(validation, labels):
    counts = {'chair': len(labels)} if labels else {}
    metadata = {
        'input': str(validation.run), 'valid_candidate_voxels': len(labels),
        'excluded_voxels': 0, 'candidate_counts_by_class': counts,
        'surface_tolerance_m': .03, 'different_class_margin_m': .02,
        'roi_world_xyz': validation.roi.tolist(), 'evaluation_only_radial_origin_compensation_m': 0.,
        'rgb_review': {'status': 'not_reviewed'}, 'predictions_used_for_labels': False,
        'source_identity': {'accepted_frames': len(validation.observations)},
        'max_sensor_to_map_roundtrip_m': 0.,
    }
    write_json(validation.output / 'reference_metadata.json', metadata)
    return labels, {key: .02 for key in labels}


@pytest.mark.parametrize('label_present', [True, False])
def test_pipeline_completes_with_nonfixed_frame_count_and_empty_distance_subset(tmp_path, monkeypatch, label_present):
    validation, labels = make_validation(tmp_path, label_present)
    monkeypatch.setattr(validation, 'prepare_reference', lambda: fake_reference(validation, labels))
    result = run_validation(validation)
    assert result['frames'] == 2
    assert json.loads((validation.output / 'validation_status.json').read_text())['status'] == 'completed'
    checks = json.loads((validation.output / 'validation_checks.json').read_text())
    assert checks['passed']
    assert checks['efficacy_metrics_available'] is label_present
    assert result['stricter_distance_sensitivity']['0.0']['full']['reference'] == 0
    before_summary = (validation.output / 'validation_summary.json').read_bytes()
    before_reference = (validation.output / 'reference_metadata.json').read_bytes()
    render_completed(validation.output)
    assert (validation.output / 'validation_summary.json').read_bytes() == before_summary
    assert (validation.output / 'reference_metadata.json').read_bytes() == before_reference
    assert result['reference']['rgb_review']['status'] == 'not_reviewed'


def test_report_uses_changed_metrics_without_mutating_review_or_result(tmp_path, monkeypatch):
    validation, labels = make_validation(tmp_path)
    validation.output.mkdir()
    fake_reference(validation, labels)
    result = validation.benchmark(labels, {key: .02 for key in labels})
    result['frames'] = 987
    result['reference']['valid_candidate_voxels'] = 999
    result['reference']['candidate_counts_by_class']['chair'] = 999
    for row in result['snapshots']['primary_end'].values():
        row['by_class']['chair']['correct'] = 432
        row['by_class']['chair']['reference'] = 999
    original = deepcopy(result)
    report = markdown_report(result)
    assert '987 帧' in report and '999 个体素' in report and '432/999' in report
    assert '42/85' not in report and '2/32' not in report and '10/25' not in report
    monkeypatch.setattr('semantic_mapping.offline.report_quality_budget.plot_results', lambda *args: None)
    render_result(result, validation.output)
    assert result == original
    assert result['reference']['rgb_review']['status'] == 'not_reviewed'


def test_reference_compensation_is_explicit_and_does_not_modify_prediction_arrays(tmp_path, monkeypatch):
    validation, _ = make_validation(tmp_path)
    assert validation.compensation == 0.
    raw = np.array([[0., 0., .9]])
    np.testing.assert_array_equal(compensate_radial(raw, 0.), raw)
    np.testing.assert_allclose(compensate_radial(raw, .1), [[0., 0., 1.]])
    np.testing.assert_array_equal(raw, [[0., 0., .9]])
    config = validation.run / 'config'
    config.mkdir()
    world = config / 'test.world'
    world.write_text('<sdf><world name="test"/></sdf>')
    (config / 'small_house_manifest.yaml').write_text(
        f'world_path: {world}\ntargets: []\n')
    triangle = np.array([[[-1., -1., 1.], [1., -1., 1.], [0., 1., 1.]]])
    indices = {name: SurfaceIndex(triangle, [0]) for name in ('visual', 'collision')}
    monkeypatch.setattr('semantic_mapping.offline.validate_quality_budget.load_scene_surfaces',
                        lambda *args: (indices, []))
    truth = np.array([[1., 0., 0., 0., 0., 0., 0., 1.],
                      [6., 0., 0., 0., 0., 0., 0., 1.]])
    monkeypatch.setattr(validation, 'load_bag_geometry', lambda: (truth, np.eye(4), .1))
    validation.output.mkdir()
    labels, _ = validation.prepare_reference()
    assert not labels
    validation.compensation = .1
    labels, _ = validation.prepare_reference()
    assert len(labels) == 1 and set(labels.values()) == {0}
    # Predictions deliberately say chair, whereas geometry says floor.
    stored = np.load(validation.trace / validation.observations[0]['file'])
    np.testing.assert_array_equal(stored['points'], np.array([[0., 0., .9]], dtype=np.float32))
    assert stored['logits'].argmax() == 3
    assert json.loads((validation.output / 'reference_metadata.json').read_text())['predictions_used_for_labels'] is False

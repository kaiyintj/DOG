"""Exercise real VoxelMap replay at fixed keys, sources and recovery boundaries."""

import json
from pathlib import Path

import numpy as np
import pytest

from semantic_mapping.offline.assess_natural_recovery import assess, verdict


def recording(root, correct_sources=0, duplicate=False, initial_error=True, return_correct=False):
    (root / 'comparison').mkdir(parents=True)
    (root / 'fusion_trace').mkdir()
    (root / 'config').mkdir()
    for name, value in [('validation_status.json', {'status': 'completed'}),
                        ('validation_checks.json', {'passed': True})]:
        (root / 'comparison' / name).write_text(json.dumps(value))
    (root / 'fusion_trace/parameters.json').write_text(json.dumps({
        'ontology_profile': 'indoor7', 'num_classes': 8, 'voxel_size': .1,
        'max_frame_evidence': 3., 'evidence_prior': 1., 'evidence_strength': 1.,
        'dynamic_voxel_ttl_sec': 0., 'voxel_ttl_sec': 0.,
        'voxel_prune_radius_m': 30., 'voxel_max_count': 250000,
    }))
    (root / 'config/phases_recorded.json').write_text(json.dumps([
        {'phase': p, 'sim_sec': t} for p, t in zip(
            ['clear_1', 'transition_to_oblique', 'oblique', 'transition_to_clear', 'clear_2', 'end'],
            [1., 31., 35., 55., 60., 150.])]))
    np.savez(root / 'comparison/reference_labels.npz',
             voxel_keys=np.array([[0, 0, 0], [10, 0, 0]]),
             class_ids=np.array([3, 4]), valid_mask=np.array([True, True]))
    events = []
    def event(stamp, chair_correct, *, key=0, source=None, process=None):
        index = len(events)
        logits = np.full((1, 8), -8., dtype=np.float32)
        logits[0, 3 if chair_correct else 1] = 8.
        file = f'frame_{index:06d}.npz'
        np.savez(root / 'fusion_trace' / file,
                 points=np.array([[key+.01, .01, .01]], dtype=np.float32),
                 reliability=np.ones(1, dtype=np.float32), logits=logits)
        events.append({'event': 'observation', 'file': file,
                       'processed_sim_sec': stamp if process is None else process,
                       'observation_ns': int(stamp*1e9),
                       'source_id': ['camera', int((stamp if source is None else source)*1e9)]})
    event(2., not initial_error)
    event(36., not initial_error)
    event(56., not initial_error)
    if return_correct:
        for i in range(8):
            event(56.1 + .3*i, True)
    # Correct input in ANOTHER voxel cannot recover the wrong key.
    event(61., True, key=1)
    # An image captured before clear_2, delayed until after it, is not a new recovery source.
    event(59., True, process=62.)
    for i in range(max(10, correct_sources)):
        event(63.+i, i < correct_sources, source=63. if duplicate else None)
    (root / 'fusion_trace/events.jsonl').write_text('\n'.join(json.dumps(e) for e in events)+'\n')
    return root


def test_wrong_inputs_and_correct_neighbour_cannot_pass_recovery_condition(tmp_path):
    run = recording(tmp_path / 'run')
    result = assess(run, tmp_path / 'audit')
    assert result['verdict'] == 'NO_CORRECT_REOBSERVATION'
    for m in ('full', 'old_quality'):
        chair = result['by_class']['chair'][m]
        assert chair['initial_wrong'] == 1
        assert chair['with_correct_input'] == 0
        assert chair['stable_at_end_all_initial_errors'] == 0
        assert chair['initial_uncovered'] == 0
        assert result['by_class']['table'][m]['initial_uncovered'] == 1
    assert result['delayed_pre_recovery_frames_not_counted_as_new'] == 1


def test_sufficient_distinct_correct_sources_make_same_voxel_recovery_evaluable(tmp_path):
    result = assess(recording(tmp_path / 'run', correct_sources=10), tmp_path / 'audit')
    assert result['verdict'] == 'RECOVERY_EVALUABLE'
    assert result['paired_chair']['both_have_six_correct_sources'] == 1
    for m in ('full', 'old_quality'):
        value = result['by_class']['chair'][m]
        assert value['with_six_correct_sources'] == 1
        assert value['stable_at_end_all_initial_errors'] == 1
        assert value['first_stable_seconds_among_final_stable'][0] >= 0


def test_duplicate_correct_source_does_not_satisfy_six_new_sources(tmp_path):
    result = assess(recording(tmp_path / 'run', correct_sources=10, duplicate=True), tmp_path / 'audit')
    assert result['verdict'] == 'CORRECT_INPUT_INSUFFICIENT'
    assert result['paired_chair']['both_have_six_correct_sources'] == 0


def test_no_initial_error_is_not_reported_as_successful_recovery(tmp_path):
    result = assess(recording(tmp_path / 'run', correct_sources=10, initial_error=False), tmp_path / 'audit')
    assert result['verdict'] == 'NO_COMMON_INITIAL_ERROR'
    assert result['by_class']['chair']['full']['initial_wrong'] == 0


def test_evaluable_inputs_do_not_require_success_and_previous_results_are_preserved(tmp_path):
    run = recording(tmp_path / 'run', correct_sources=6)
    # Repeated later wrong inputs can undo a recovery despite sufficient correct inputs.
    output = tmp_path / 'audit'
    result = assess(run, output)
    assert result['verdict'] == 'RECOVERY_EVALUABLE'
    assert result['by_class']['chair']['full']['not_stable_at_end_all_initial_errors'] == 1
    original = (output / 'summary.json').read_text()
    with pytest.raises(ValueError, match='new or empty'):
        assess(run, output)
    assert (output / 'summary.json').read_text() == original


def test_missing_target_reference_and_failed_comparison_are_explicit(tmp_path):
    assert verdict(0, [])[0] == 'NO_TARGET_REFERENCE'
    run = recording(tmp_path / 'run')
    (run / 'comparison/validation_status.json').write_text('{"status":"failed"}')
    with pytest.raises(ValueError, match='completed'):
        assess(run, tmp_path / 'audit')
    assert not (tmp_path / 'audit').exists()


def test_manual_cohort_retains_errors_already_corrected_while_finding_returned_view(tmp_path):
    run = recording(tmp_path / 'run', correct_sources=10, return_correct=True)
    default = assess(run, tmp_path / 'default')
    assert default['verdict'] == 'NO_COMMON_INITIAL_ERROR'
    manual = assess(run, tmp_path / 'manual', cohort_origin='transition_to_clear')
    assert manual['verdict'] == 'RECOVERY_EVALUABLE'
    assert manual['cohort_start_sim_sec'] == 55.
    assert manual['recovery_start_sim_sec'] == 60.
    for m in ('full', 'old_quality'):
        chair = manual['by_class']['chair'][m]
        assert chair['initial_wrong'] == 1
        assert chair['correct_on_stationary_arrival'] == 1
        assert chair['with_six_correct_sources'] == 1
        assert chair['stable_at_end_all_initial_errors'] == 1

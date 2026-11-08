"""Compare quality budgets on an unchanged recording and audit one error history."""

import argparse
from collections import defaultdict
import csv
import gzip
import json
from pathlib import Path

import numpy as np

from semantic_mapping.offline.fusion_mechanism_probe import make_map, read_frame
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap


METHODS = ('current_fusion', 'old_quality_budget')


class OldQualityBudgetMap(VoxelMap):
    """Change only the per-frame budget; keep the current runtime update path."""

    def _frame_evidence(self, point_count, reliability_sum):
        return min(reliability_sum, self.max_frame_evidence)


class Recovery:
    """Track actual distinct-source updates, including failures and later reversions."""

    def __init__(self, label):
        self.label = label
        self.seen = set()
        self.correct_inputs = 0
        self.input_streak = self.max_input_streak = self.streak = 0
        self.first_correct = self.first_stable = self.stable_sec = None
        self.reverted = False
        self.prediction = -1

    def observe(self, source, probability, prediction, processed_sec):
        if source in self.seen:
            return
        self.seen.add(source)
        correct = int(np.argmax(probability)) == self.label
        self.correct_inputs += int(correct)
        self.input_streak = self.input_streak + 1 if correct else 0
        self.max_input_streak = max(self.max_input_streak, self.input_streak)
        self.set_prediction(prediction)
        self.streak = self.streak + 1 if prediction == self.label else 0
        if prediction == self.label and self.first_correct is None:
            self.first_correct = len(self.seen)
        if self.streak >= 6 and self.first_stable is None:
            self.first_stable, self.stable_sec = len(self.seen), processed_sec

    def set_prediction(self, prediction):
        self.prediction = prediction
        if prediction != self.label:
            self.streak = 0
            self.reverted |= self.first_stable is not None

    @property
    def eligible(self):
        return len(self.seen) >= 6 and self.correct_inputs > 0

    @property
    def stable_at_end(self):
        return self.streak >= 6


def advance_alpha(alpha, delta, prior, maximum):
    """Apply the runtime's float32 additive update and total-evidence rescaling."""
    updated = np.asarray(alpha, dtype=np.float32).copy()
    updated += np.asarray(delta, dtype=np.float32)
    scale = 1.
    if float(np.sum(updated)) > maximum:
        evidence = np.maximum(updated - prior, 0.)
        scale = (maximum - len(alpha) * prior) / float(np.sum(evidence))
        updated = (prior + evidence * scale).astype(np.float32)
    return updated, scale


def stationary_projection(alpha, mean_delta, prior, maximum, label, limit=500):
    """Hypothetical mean-input continuation; no recorded sources or time are invented."""
    current = np.asarray(alpha, dtype=np.float32).copy()
    rows, first, stable, streak = [], None, None, 0
    for count in range(limit + 1):
        if count:
            current, _ = advance_alpha(current, mean_delta, prior, maximum)
            correct = int(np.argmax(current)) == label
            streak = streak + 1 if correct else 0
            if correct and first is None:
                first = count
            if streak >= 6 and stable is None:
                stable = count
        probability = current / np.sum(current)
        rows.append({'additional_equivalent_updates': count,
                     'reference_probability': float(probability[label]),
                     'strongest_other_probability': float(np.max(np.delete(probability, label)))})
    total = float(np.sum(mean_delta))
    result = {'assumption': ('Repeat the mean evidence vector of ALL actual post-start updates; '
                             'hypothetical fresh sources, no decay or spatial removal.'),
              'real_new_observations': 0, 'limit_equivalent_updates': limit,
              'mean_added_evidence': total,
              'mean_input_probability': (mean_delta / total).tolist() if total > 0 else None,
              'first_correct_additional_updates': first,
              'stable_additional_updates': stable,
              'censored_at_limit': stable is None}
    return result, rows


def map_snapshot(maps, labels):
    """Keep uncovered reference voxels separate from covered classification errors."""
    result = {}
    for method, voxel_map in maps.items():
        covered, correct, probabilities = 0, 0, []
        by_class, states = {}, {}
        for key, label in labels.items():
            present = key in voxel_map.voxels
            probability = voxel_map.get_probabilities(key)
            prediction = int(np.argmax(probability)) if present else -1
            covered += int(present)
            correct += int(prediction == label)
            if present:
                probabilities.append(float(probability[label]))
            state = {'covered': present, 'prediction': prediction,
                     'reference_probability': float(probability[label]) if present else None,
                     'evidence': float(np.sum(voxel_map.voxels[key]['alpha'])
                                       - voxel_map.K * voxel_map.evidence_prior)
                     if present else 0.}
            states[key] = state
            counts = by_class.setdefault(str(label), {'reference': 0, 'covered': 0, 'correct': 0})
            counts['reference'] += 1
            counts['covered'] += int(present)
            counts['correct'] += int(prediction == label)
        result[method] = {
            'reference_voxels': len(labels), 'covered': covered,
            'uncovered': len(labels) - covered,
            'correct': correct, 'wrong_covered': covered - correct,
            'agreement_on_fixed_reference': correct / len(labels),
            'agreement_on_covered': correct / covered if covered else None,
            'mean_reference_probability_covered': float(np.mean(probabilities))
            if probabilities else None, 'by_class_id': by_class, 'states': states}
    common = [key for key in labels if all(result[m]['states'][key]['covered'] for m in METHODS)]
    result['paired_common_covered'] = {
        'count': len(common),
        **{m: sum(result[m]['states'][key]['prediction'] == labels[key] for key in common)
           for m in METHODS}}
    return result


def recovery_summary(trackers, start):
    common = set(trackers[METHODS[0]]) & set(trackers[METHODS[1]])
    common_eligible = [key for key in common if all(trackers[m][key].eligible for m in METHODS)]
    result = {'common_initial_wrong': len(common), 'common_eligible': len(common_eligible)}
    for method, values in trackers.items():
        own = list(values.values())
        shared = [values[key] for key in common_eligible]
        result[method] = {
            'own_initial_wrong': len(own),
            'not_reobserved': sum(not t.seen for t in own),
            'eligible': sum(t.eligible for t in own),
            'sustained_input': sum(t.max_input_streak >= 6 for t in own),
            'ever_stable': sum(t.first_stable is not None for t in own),
            'stable_at_end': sum(t.stable_at_end for t in own),
            'reverted_after_stability': sum(t.reverted for t in own),
            'common_eligible_stable_at_end': sum(t.stable_at_end for t in shared),
            'common_eligible_stable_sim_seconds': [
                t.stable_sec - start for t in shared if t.stable_at_end],
            'common_eligible_stable_new_sources': [
                t.first_stable for t in shared if t.stable_at_end]}
    return result


def write_csv(path, rows):
    if not rows:
        return
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'wt', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def run_ablation(run_directory, reference_directory, output, focus_key):
    """Replay two actual maps, with geometry labels used exclusively for evaluation."""
    run_directory, reference_directory = Path(run_directory).resolve(), Path(reference_directory)
    output, focus_key = Path(output), tuple(focus_key)
    trace = run_directory / 'fusion_trace'
    parameters = json.loads((trace / 'parameters.json').read_text())
    metadata = json.loads((reference_directory / 'reference_metadata.json').read_text())
    if metadata['input'] != str(run_directory):
        raise ValueError('Reference belongs to another recording/map frame')
    for name in ('ontology_profile', 'voxel_size'):
        if parameters[name] != metadata[name]:
            raise ValueError(f'Reference {name} differs from the recording')
    if parameters.get('evidence_decay', 1.) != 1.:
        raise ValueError('This diagnostic requires the recorded static no-decay setting')
    with np.load(reference_directory / 'reference_labels.npz', allow_pickle=False) as data:
        labels = {tuple(k): int(v) for k, v in zip(
            data['voxel_keys'][data['valid_mask']], data['class_ids'][data['valid_mask']])}
    if focus_key not in labels:
        raise ValueError('Diagnostic voxel is not a valid reference candidate')
    if output.exists() and any(output.iterdir()):
        raise ValueError('Use a new empty output directory; existing results are preserved')
    output.mkdir(parents=True, exist_ok=True)
    profile = open_profile(parameters['ontology_profile'])
    maps = {METHODS[0]: make_map(parameters),
            METHODS[1]: make_map(parameters, OldQualityBudgetMap)}
    recording = json.loads((run_directory / 'result.json').read_text())['recording']
    times = {v['name']: v['sim_sec'] for v in recording['motion_observation']['checkpoints']}
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    boundaries = {'history_end': times['turn_back'], 'return_stop': times['return_stop'],
                  'primary_end': times['complete'],
                  'recording_end': max(e['processed_sim_sec'] for e in events)}
    if not list(boundaries.values()) == sorted(set(boundaries.values())):
        raise ValueError('Recorded phase boundaries must be strictly increasing')
    snapshots, tracks, diagnostic, budget_rows, snapshot_rows = {}, {}, [], [], []
    hist_components, new_components, post_deltas, focus_start = {}, {}, {}, {}
    totals = {m: defaultdict(float) for m in METHODS}
    observations = prunes = acceptance_mismatches = cap_hits = 0
    reconstruction_error = 0.

    def capture(phase):
        snapshot = map_snapshot(maps, labels)
        for method in METHODS:
            states = snapshot[method].pop('states')
            for key, state in states.items():
                snapshot_rows.append({'phase': phase, 'method': method,
                                      'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                                      'reference_class': profile.classes[labels[key]], **state})
            if phase == 'history_end':
                for window in ('primary', 'extended'):
                    tracks.setdefault(window, {})[method] = {
                        key: Recovery(labels[key]) for key, state in states.items()
                        if state['covered'] and state['prediction'] != labels[key]}
                voxel_map = maps[method]
                voxel = voxel_map.voxels.get(focus_key)
                if voxel is None:
                    raise ValueError('Diagnostic voxel was not observed in the history phase')
                focus_start[method] = voxel['alpha'].copy()
                hist_components[method] = voxel['alpha'].astype(float) - voxel_map.evidence_prior
                new_components[method] = np.zeros(profile.K)
                post_deltas[method] = []
        snapshots[phase] = snapshot

    for event in events:
        stamp = event['processed_sim_sec']
        for phase, boundary in boundaries.items():
            if phase not in snapshots and stamp > boundary:
                capture(phase)
        active_windows = [w for w in tracks if w == 'extended' or stamp <= times['complete']]
        if event['event'] == 'prune':
            for method, voxel_map in maps.items():
                voxel_map.prune(event['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                                dynamic_ttl_sec=parameters.get('dynamic_voxel_ttl_sec', 0),
                                stale_ttl_sec=parameters.get('voxel_ttl_sec', 0),
                                center=event['center'],
                                max_distance_m=parameters.get('voxel_prune_radius_m', 0),
                                max_count=parameters.get('voxel_max_count', 0))
                for window in active_windows:
                    for key, tracker in tracks[window][method].items():
                        if key not in voxel_map.voxels:
                            tracker.set_prediction(-1)
                if method in hist_components and focus_key not in voxel_map.voxels:
                    hist_components[method][:] = 0.
                    new_components[method][:] = 0.
            prunes += 1
            continue
        if event['event'] != 'observation':
            raise ValueError(f'Unsupported event: {event["event"]}')
        frame = read_frame(trace, event, profile.K)
        focus_mask = np.all(np.floor(frame['points'] / parameters['voxel_size']).astype(int)
                            == focus_key, axis=1)
        quality = np.clip(frame['reliability'][focus_mask], 0., 1.)
        for method, voxel_map in maps.items():
            prior = voxel_map.evidence_prior
            before = voxel_map.voxels.get(focus_key, {}).get(
                'alpha', np.full(profile.K, prior, dtype=np.float32)).copy()
            voxel_map.update(**frame, timestamp_sec=event['observation_ns'] / 1e9,
                             source_id=tuple(event['source_id']))
            period = 'history' if stamp <= times['turn_back'] else 'post'
            injected = sum(e for e, _ in voxel_map.last_effective_updates.values())
            local = sum(e for key, (e, _) in voxel_map.last_effective_updates.items()
                        if key in labels)
            totals[method][f'{period}_all_injected'] += injected
            totals[method][f'{period}_local_injected'] += local
            budget_rows.append({'frame': event['file'], 'processed_sec': stamp, 'method': method,
                                'period': period, 'all_injected': injected,
                                'local_injected': local,
                                'positive_voxels': len(voxel_map.last_effective_updates)})
            for key, (effective, probability) in voxel_map.last_effective_updates.items():
                for window in active_windows:
                    tracker = tracks[window][method].get(key)
                    if tracker is not None:
                        tracker.observe(tuple(event['source_id']), probability,
                                        int(np.argmax(voxel_map.get_probabilities(key))), stamp)
                if key != focus_key:
                    continue
                delta = voxel_map.evidence_strength * effective * probability
                predicted_alpha, scale = advance_alpha(before, delta, prior,
                                                       voxel_map.max_total_evidence)
                actual = voxel_map.voxels[key]['alpha']
                reconstruction_error = max(reconstruction_error,
                                           float(np.max(np.abs(predicted_alpha - actual))))
                if period == 'post':
                    hist_components[method] *= scale
                    new_components[method] = (new_components[method] + delta) * scale
                    post_deltas[method].append(delta)
                    cap_hits += int(scale < 1.)
                    reconstructed = prior + hist_components[method] + new_components[method]
                    reconstruction_error = max(reconstruction_error,
                                               float(np.max(np.abs(reconstructed - actual))))
                diagnostic.append({
                    'method': method, 'frame': event['file'], 'processed_sec': stamp,
                    'source_camera': event['source_id'][0], 'source_ns': event['source_id'][1],
                    'period': period, 'points': int(len(quality)),
                    'mean_quality': float(np.mean(quality)), 'effective_injection': effective,
                    'cap_scale': scale,
                    'evidence_before': float(np.sum(before) - profile.K * prior),
                    'evidence_after': float(np.sum(actual) - profile.K * prior),
                    **{f'input_p_{i}': float(p) for i, p in enumerate(probability)},
                    **{f'alpha_{i}': float(a) for i, a in enumerate(actual)}})
        left, right = [maps[m].last_effective_updates for m in METHODS]
        acceptance_mismatches += len(set(left) ^ set(right))
        for key in left.keys() & right.keys():
            if not np.array_equal(left[key][1], right[key][1]):
                raise AssertionError('Input class distributions differ between quality arms')
        observations += 1
        if observations % 25 == 0:
            print(f'Paired quality replay: {observations} observations', flush=True)
    for phase in boundaries:
        if phase not in snapshots:
            capture(phase)
    if reconstruction_error > 1e-4:
        raise AssertionError(f'Diagnostic evidence decomposition drifted: {reconstruction_error}')

    focus, projections, projection_rows = {}, {}, []
    label = labels[focus_key]
    for method, voxel_map in maps.items():
        end = voxel_map.voxels.get(focus_key)
        if end is None or not post_deltas[method]:
            raise ValueError('Diagnostic voxel needs later updates and a retained final state')
        initial_alpha = focus_start[method]
        rival = int(np.argmax(initial_alpha))
        actual = end['alpha']
        delta_total = np.sum(post_deltas[method], axis=0)
        mean_delta = np.mean(post_deltas[method], axis=0)
        focus[method] = {
            'initial_class': profile.classes[rival],
            'initial_alpha': initial_alpha.tolist(), 'final_alpha': actual.tolist(),
            'initial_evidence': float(np.sum(initial_alpha)
                                      - profile.K * voxel_map.evidence_prior),
            'final_evidence': float(np.sum(actual) - profile.K * voxel_map.evidence_prior),
            'initial_reference_probability': float(initial_alpha[label] / np.sum(initial_alpha)),
            'final_reference_probability': float(actual[label] / np.sum(actual)),
            'final_class': profile.classes[int(np.argmax(actual))],
            'actual_later_updates': len(post_deltas[method]),
            'actual_later_added_evidence': float(np.sum(delta_total)),
            'historical_rival_gap_initial': float(initial_alpha[rival] - initial_alpha[label]),
            'historical_rival_gap_retained': float(
                hist_components[method][rival] - hist_components[method][label]),
            'later_margin_against_initial_rival': float(
                new_components[method][label] - new_components[method][rival]),
            'remaining_gap_to_initial_rival': float(actual[rival] - actual[label]),
            'retained_history_evidence': float(np.sum(hist_components[method])),
            'retained_new_evidence': float(np.sum(new_components[method])),
            'competing_classes': {
                name: {'remaining_gap': float(actual[i] - actual[label]),
                       'mean_margin_gain_per_update': float(mean_delta[label] - mean_delta[i])}
                for i, name in enumerate(profile.classes) if i != label},
        }
        projections[method], rows = stationary_projection(
            actual, mean_delta, voxel_map.evidence_prior, voxel_map.max_total_evidence, label)
        projection_rows.extend({'method': method, **row} for row in rows)
    result = {
        'scope': 'paired_recorded_quality_ablation_with_partial_geometry_reference',
        'input': str(run_directory), 'reference': str(reference_directory.resolve()),
        'observations_replayed': observations, 'prune_events_replayed': prunes,
        'distinct_recorded_sources': len({tuple(e['source_id']) for e in events
                                          if e['event'] == 'observation'}),
        'reference_voxels': len(labels), 'classes': profile.classes,
        'phase_boundaries_processed_sim_sec': boundaries,
        'methods': {'current_fusion': 'min(N, support_limit) * mean(r)',
                    'old_quality_budget': 'min(sum(r), support_limit); all other rules unchanged'},
        'snapshots': snapshots, 'injection_totals': {m: dict(v) for m, v in totals.items()},
        'recovery': {w: recovery_summary(t, times['turn_back']) for w, t in tracks.items()},
        'diagnostic_voxel': {'key': list(map(int, focus_key)),
                             'reference_class': profile.classes[label],
                             'maximum_points_per_observation': max(
                                 r['points'] for r in diagnostic),
                             'frame_support_limit': maps[METHODS[0]].max_frame_evidence,
                             'methods': focus},
        'hypothetical_stationary_continuation': projections,
        'checks': {'paired_positive_update_mismatches': acceptance_mismatches,
                   'max_evidence_reconstruction_error': reconstruction_error,
                   'focus_post_cap_hits_both_arms': cap_hits},
        'strict_semantic_gt_ready': False, 'independent_recordings': 1,
        'limitations': [
            'Geometry labels are unverified local candidates, not strict semantic ground truth.',
            'The old-quality arm restores one formula, not the complete historical algorithm.',
            'Primary includes return motion; extended also includes subsequent navigation.',
            'Voxel counts are correlated observations, not independent experimental repetitions.',
            'The diagnostic voxel was selected after the earlier readiness scan.',
            'Stationary continuation uses all later inputs, including wrong inputs, to define '
            'a constant mean evidence vector; no new real data or future elapsed time is claimed.']
    }
    recovery_rows = []
    for window, trackers in tracks.items():
        common = set(trackers[METHODS[0]]) & set(trackers[METHODS[1]])
        for method, values in trackers.items():
            for key, tracker in values.items():
                recovery_rows.append({
                    'window': window, 'method': method,
                    'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                    'reference_class': profile.classes[labels[key]],
                    'common_initial_error': key in common, 'new_sources': len(tracker.seen),
                    'correct_inputs': tracker.correct_inputs,
                    'max_correct_input_streak': tracker.max_input_streak,
                    'eligible': tracker.eligible, 'first_correct_source': tracker.first_correct,
                    'first_stable_source': tracker.first_stable,
                    'first_stable_processed_sec': tracker.stable_sec,
                    'stable_at_end': tracker.stable_at_end, 'ever_reverted': tracker.reverted})
    write_csv(output / 'reference_snapshots.csv', snapshot_rows)
    write_csv(output / 'frame_budgets.csv.gz', budget_rows)
    write_csv(output / 'diagnostic_history.csv', diagnostic)
    write_csv(output / 'recovery_candidates.csv', recovery_rows)
    write_csv(output / 'hypothetical_continuation.csv', projection_rows)
    (output / 'ablation_summary.json').write_text(
        json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    plot_results(output, result, diagnostic, projection_rows, label)
    write_report(output, result)
    return result


def plot_results(output, result, diagnostic, projection_rows, label):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = ('#246ca6', '#bc5b21')
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6), constrained_layout=True)
    phases = list(result['snapshots'])
    class_count = len(result['diagnostic_voxel']['methods'][METHODS[0]]['initial_alpha'])
    for method, color in zip(METHODS, colors):
        values = [result['snapshots'][p][method]['agreement_on_fixed_reference'] * 100
                  for p in phases]
        axes[0].plot(range(len(phases)), values, 'o-', color=color, label=method)
        rows = [r for r in diagnostic if r['method'] == method]
        probabilities = [r[f'alpha_{label}'] / sum(r[f'alpha_{i}'] for i in range(class_count))
                         for r in rows]
        axes[1].plot([r['processed_sec'] for r in rows], probabilities, color=color, label=method)
    coverage = [result['snapshots'][p][METHODS[0]]['covered'] for p in phases]
    ticks = [f'{name}\n{count} covered' for name, count in zip(
        ['History', 'Returned', 'Primary end', 'End'], coverage)]
    axes[0].set(xticks=range(len(phases)), xticklabels=ticks,
                ylabel=f'Correct / all {result["reference_voxels"]} candidates (%)',
                title='Actual full-record replay')
    rows = [r for r in diagnostic if r['method'] == METHODS[0] and r['period'] == 'post']
    axes[1].scatter([r['processed_sec'] for r in rows], [r[f'input_p_{label}'] for r in rows],
                    s=18, color='#777777', label='Actual later input P(reference)')
    axes[1].axvline(result['phase_boundaries_processed_sim_sec']['history_end'], ls=':', c='black')
    axes[1].set(xlabel='Recorded processed simulation time (s)', ylabel='P(reference class)',
                title=f'Diagnostic voxel {result["diagnostic_voxel"]["key"]}')
    for index, (method, color) in enumerate(zip(METHODS, colors)):
        d = result['diagnostic_voxel']['methods'][method]
        axes[2].bar(np.arange(2) + (index - .5) * .35,
                    [d['historical_rival_gap_retained'], d['later_margin_against_initial_rival']],
                    width=.35, color=color, label=method)
    axes[2].set(xticks=[0, 1], xticklabels=['Retained historical gap', 'Actual later margin'],
                ylabel='Class evidence difference', title='Evidence against initial wrong class')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(fontsize=7)
    fig.suptitle('Unchanged run_04 input; local geometric references remain candidates')
    fig.savefig(output / 'actual_ablation.png', dpi=160)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(9, 4.5), constrained_layout=True)
    for method, color in zip(METHODS, colors):
        rows = [r for r in projection_rows if r['method'] == method]
        x = [r['additional_equivalent_updates'] for r in rows]
        ax.plot(x, [r['reference_probability'] for r in rows], color=color,
                label=f'{method}: reference')
        ax.plot(x, [r['strongest_other_probability'] for r in rows], ls='--', color=color,
                label=f'{method}: strongest other')
    ax.set(xlabel='Additional hypothetical updates (not real observations or seconds)',
           ylabel='Map probability', title='Numerical continuation: unchanged mean later evidence')
    ax.grid(alpha=.2)
    ax.legend(fontsize=8)
    fig.savefig(output / 'hypothetical_continuation.png', dpi=160)
    plt.close(fig)


def write_report(output, result):
    support_limit = result['diagnostic_voxel']['frame_support_limit']
    lines = ['# 固定记录的质量预算对照与纠错证据诊断', '',
             f'输入：`{result["input"]}`。参考：`{result["reference"]}`。', '',
             f'完整回放 {result["observations_replayed"]} 个观测、'
             f'{result["prune_events_replayed"]} 次剪枝。仅比较质量预算公式：', '',
             f'- 当前：`min(N, {support_limit:g}) * mean(r)`。',
             f'- 旧质量预算：`min(sum(r), {support_limit:g})`。', '',
             '两组共用原始点、完整概率、可靠度、源身份、顺序、记录时间、历史不衰减、'
             '总证据上限及剪枝。旧预算对照不等于历史完整算法。', '',
             '## 真实记录结果', '',
             '| 阶段 | 当前参考一致体素 | 旧预算参考一致体素 | 共同覆盖 |',
             '| --- | ---: | ---: | ---: |']
    for phase, values in result['snapshots'].items():
        lines.append(f'| {phase} | {values[METHODS[0]]["correct"]} | '
                     f'{values[METHODS[1]]["correct"]} | '
                     f'{values["paired_common_covered"]["count"]} |')
    current, old = [sum(value for key, value in result['injection_totals'][method].items()
                        if key.endswith('_all_injected')) for method in METHODS]
    final = result['snapshots']['recording_end']
    difference = 100 * (final[METHODS[0]]['agreement_on_fixed_reference']
                        - final[METHODS[1]]['agreement_on_fixed_reference'])
    lines += ['', f'整段记录实际注入量（总 alpha 限幅之前）为当前 {current:.4f}、旧预算 '
              f'{old:.4f}，减少 {100 * (1 - current / old):.2f}%。终点局部参考一致率'
              f'差为 {difference:+.2f} 个百分点。']
    for class_id, name in enumerate(result['classes']):
        if name not in ('chair', 'table'):
            continue
        counts = [final[method]['by_class_id'].get(str(class_id)) for method in METHODS]
        if all(counts):
            lines.append(f'{name} 的终点参考一致数：当前 {counts[0]["correct"]}/'
                         f'{counts[0]["reference"]}，旧预算 {counts[1]["correct"]}/'
                         f'{counts[1]["reference"]}。')
    lines += ['', '分母是固定局部参考候选数；未覆盖单独记录，不把未覆盖先验当正确预测。'
              '这不是严格真值准确率或全场景 mIoU。', '',
              '| 窗口 | 共同初始错误 | 共同初步合格 | 当前稳定纠正 | 旧预算稳定纠正 |',
              '| --- | ---: | ---: | ---: | ---: |']
    for window, values in result['recovery'].items():
        lines.append(f'| {window} | {values["common_initial_wrong"]} | '
                     f'{values["common_eligible"]} | '
                     f'{values[METHODS[0]]["common_eligible_stable_at_end"]} | '
                     f'{values[METHODS[1]]["common_eligible_stable_at_end"]} |')
    lines += ['', '初步合格要求两组共同初始错误、各有六个不同源正更新及至少一次正确输入；'
              '稳定纠正要求连续六次有效更新后的地图类别正确。纠正后反复、观察不足和未纠正'
              '样本均保留。终点稳定要求末尾连续六次均正确，曾稳定后再错、最后仅短暂恢复'
              '不算重新稳定。时间自固定回看起点计算，包含转向；延长段包含后续导航。', '',
              '![实际回放](actual_ablation.png)', '', '## 单体素证据诊断', '',
              f'诊断体素 `{result["diagnostic_voxel"]["key"]}`，参考类别 '
              f'`{result["diagnostic_voxel"]["reference_class"]}`；由此前样本扫描选出，'
              '不是随机测试样本。', '',
              '| 方法 | 初始证据总量 | 后续新增证据 | 保留历史错误优势 | 后续抵消量 | 最终类别 |',
              '| --- | ---: | ---: | ---: | ---: | --- |']
    for method, d in result['diagnostic_voxel']['methods'].items():
        lines.append(f'| {method} | {d["initial_evidence"]:.4f} | '
                     f'{d["actual_later_added_evidence"]:.4f} | '
                     f'{d["historical_rival_gap_retained"]:.4f} | '
                     f'{d["later_margin_against_initial_rival"]:.4f} | {d["final_class"]} |')
    max_points = result['diagnostic_voxel']['maximum_points_per_observation']
    budget_note = ('两种质量预算公式在这里相同，不能把该体素未纠正归因于新质量限幅。'
                   if max_points <= support_limit else
                   '存在超过支持上限的观测，应按两组逐次预算判断差异。')
    lines += ['', f'本诊断体素每次最多 {max_points} 个点，支持上限 {support_limit:g}。'
              f'{budget_note}类别判断取全部类别的'
              'argmax；除初始错误类别外，wall 等其它竞争类别也必须被超过。', '',
              '## 假设输入分布持续不变的数值续推', '',
              '从各组实际终点继续加证据；每次加量取该体素回看起点后**全部实际更新**的'
              '证据向量均值（包含错误输入），保留总量限幅。假设后续为真正的新源，且没有'
              '衰减或空间删除；没有伪装成新录制帧，也不换算成未来秒数。', '',
              '| 方法 | 再需等效更新：首次正确 | 再需等效更新：连续六次正确 |',
              '| --- | ---: | ---: |']
    for method, d in result['hypothetical_stationary_continuation'].items():
        lines.append(f'| {method} | {d["first_correct_additional_updates"]} | '
                     f'{d["stable_additional_updates"]} |')
    lines += ['', '`None` 表示500次假设更新内未达到，不等于永远不能纠正。'
              '该表是条件数值估计，不能当成真实纠错速度或成功率。', '',
              '![假设续推](hypothetical_continuation.png)', '', '## 复现与文件', '',
              '从 `/home/yk/ws/src/semantic_mapping` 源码目录运行 '
              '`python3 -m semantic_mapping.offline.fusion_correction_ablation`，'
              '传入原记录、`--reference`、新的空 `--output` 和 `--voxel 22 2 1`。'
              '需要 NumPy、Matplotlib 及项目现有 Python 依赖；不用启动 ROS/Gazebo。'
              'Ctrl+C 可中止，已有结果不覆盖。', '',
              '- `ablation_summary.json`：统计、参数口径和数值续推结论。',
              '- `reference_snapshots.csv`：每阶段两组的全部局部参考体素。',
              '- `recovery_candidates.csv`：两组初始错误、观察不足、纠正与反复。',
              '- `frame_budgets.csv.gz`：实际每帧注入量。',
              '- `diagnostic_history.csv`：诊断体素的全部输入概率、质量、alpha及限幅。',
              '- `hypothetical_continuation.csv`：假设续推曲线，独立于实际回放。', '',
              '局部参考仍需独立核验；仅一条历史保留记录，体素不是独立重复实验。'
              '本次未采集新仿真、运行导航或硬件，未验证正式算法收益。', '']
    (output / 'README.md').write_text('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--voxel', type=int, nargs=3, required=True)
    args = parser.parse_args()
    result = run_ablation(args.run_directory, args.reference, args.output, args.voxel)
    print(json.dumps({'output': str(args.output), 'checks': result['checks'],
                      'recovery': result['recovery'],
                      'diagnostic_voxel': result['diagnostic_voxel'],
                      'hypothetical_stationary_continuation':
                      result['hypothetical_stationary_continuation']},
                     indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()

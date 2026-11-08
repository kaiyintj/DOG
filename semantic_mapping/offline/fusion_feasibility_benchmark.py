"""Run a paper-oriented offline feasibility benchmark, retaining negative outcomes."""

import argparse
from collections import defaultdict
import csv
import gzip
import json
from pathlib import Path

import numpy as np
from scipy.stats import rankdata

from semantic_mapping.offline.fusion_correction_ablation import OldQualityBudgetMap, Recovery
from semantic_mapping.offline.fusion_mechanism_probe import (
    UnboundedIntervalMap, make_map, read_frame, subset, voxel_groups,
)
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap


METHODS = ('full', 'old_quality', 'no_source_identity', 'unbounded_interval',
           'source_frame_average', 'quality_frame_average')


class NoSourceIdentityMap(VoxelMap):
    """Ablate source attribution: cloud time replaces image-source support time."""

    def update(self, *args, source_id=None, **kwargs):
        return super().update(*args, source_id=None, **kwargs)


class SourceFrameAverageMap(VoxelMap):
    """Average the common reliability-weighted frame posterior over unique sources."""

    def __init__(self, *args, **kwargs):
        kwargs['max_total_evidence'] = 1e9
        super().__init__(*args, **kwargs)

    def _frame_evidence(self, point_count, reliability_sum):
        return 1.

    def _evidence_interval_scale(self, elapsed_sec):
        return float(elapsed_sec > 0.)

    def get_probabilities(self, key):
        return self.get_evidence_probabilities(key)


class QualityFrameAverageMap(SourceFrameAverageMap):
    """Use frame mean quality as the averaging weight, without a point-support factor."""

    def _frame_evidence(self, point_count, reliability_sum):
        return reliability_sum / point_count


def method_maps(parameters):
    types = (VoxelMap, OldQualityBudgetMap, NoSourceIdentityMap, UnboundedIntervalMap,
             SourceFrameAverageMap, QualityFrameAverageMap)
    return {name: make_map(parameters, cls) for name, cls in zip(METHODS, types)}


def write_rows(path, rows):
    opener = gzip.open if path.suffix == '.gz' else open
    with opener(path, 'wt', newline='') as stream:
        if rows:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def auc_score(scores, correct):
    """Measure discrimination of a quality score; do not treat it as a calibrated probability."""
    correct = np.asarray(correct, dtype=bool)
    positive, negative = int(correct.sum()), int((~correct).sum())
    if not positive or not negative:
        return None
    ranks = rankdata(scores, method='average')
    return float((ranks[correct].sum() - positive * (positive + 1) / 2)
                 / (positive * negative))


def reference_metrics(voxel_map, labels, classes):
    covered = [key for key in labels if key in voxel_map.voxels]
    true = np.array([labels[key] for key in covered], dtype=int)
    probabilities = np.array([voxel_map.get_probabilities(key) for key in covered])
    prediction = probabilities.argmax(axis=1) if covered else np.array([], dtype=int)
    correct = int(np.sum(prediction == true))
    by_class, ious = {}, []
    for label in sorted(set(labels.values())):
        reference_count = sum(value == label for value in labels.values())
        gt = true == label
        hit = prediction == label
        union = int(np.sum(gt | hit))
        intersection = int(np.sum(gt & hit))
        by_class[classes[label]] = {
            'reference': reference_count, 'covered': int(gt.sum()), 'correct': intersection,
            'IoU_on_covered': intersection / union if union else None}
        if union:
            ious.append(intersection / union)
    return {
        'reference': len(labels), 'covered': len(covered), 'correct': correct,
        'coverage': len(covered) / len(labels) if labels else None,
        'agreement_on_fixed_domain': correct / len(labels) if labels else None,
        'agreement_on_covered': correct / len(covered) if covered else None,
        'reference_class_mean_IoU_on_covered': float(np.mean(ious)) if ious else None,
        'reference_NLL_on_covered': float(np.mean(-np.log(np.clip(
            probabilities[np.arange(len(true)), true], 1e-12, 1.)))) if covered else None,
        'reference_Brier_on_covered': float(np.mean(np.sum(
            (probabilities - np.eye(voxel_map.K)[true]) ** 2, axis=1))) if covered else None,
        'by_class': by_class}


def quality_audit(observations, labels, classes, edges):
    records, summary = [], {}
    for key, values in observations.items():
        for value in values:
            frame = value['frame']
            weights = np.clip(frame['reliability'], 0., 1.)
            q = float(np.mean(weights))
            probability = VoxelMap.softmax(frame['logits'])
            if probability.ndim == 1:
                probability = np.tile(probability, (len(weights), 1))
            probability = np.sum(weights[:, None] * probability, axis=0) / np.sum(weights)
            records.append({'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                            'frame': value['event']['file'], 'class': classes[labels[key]],
                            'points': len(weights), 'quality': q,
                            'input_correct': int(np.argmax(probability)) == labels[key]})
    for name in sorted({row['class'] for row in records}):
        selected = [row for row in records if row['class'] == name]
        summary[name] = {
            'frame_voxel_observations': len(selected),
            'correct_inputs': sum(row['input_correct'] for row in selected),
            'quality_AUROC': auc_score([r['quality'] for r in selected],
                                       [r['input_correct'] for r in selected]),
            'mean_quality_correct': mean_or_none(
                [r['quality'] for r in selected if r['input_correct']]),
            'mean_quality_wrong': mean_or_none(
                [r['quality'] for r in selected if not r['input_correct']]),
            'bins': []}
        for left, right in zip(edges[:-1], edges[1:]):
            group = [r for r in selected if left <= r['quality'] < right
                     or right == edges[-1] and r['quality'] == right]
            summary[name]['bins'].append({
                'lower': left, 'upper': right, 'count': len(group),
                'input_reference_agreement': mean_or_none([r['input_correct'] for r in group])})
    return summary, records


def mean_or_none(values):
    return float(np.mean(values)) if values else None


def find_cases(observations, labels, specification):
    """Select recorded transitions by input/reference agreement, never by method results."""
    groups = defaultdict(list)
    warmup = specification['warmup_sources']
    for key, values in sorted(observations.items()):
        states = [value['input_correct'] for value in values]
        found = set()
        for index in range(warmup, len(values)):
            previous = states[index - warmup:index]
            if len(set(previous)) != 1 or states[index] == previous[0]:
                continue
            direction = 'correct_to_wrong' if previous[0] else 'wrong_to_correct'
            if direction in found:
                continue
            found.add(direction)
            groups[(labels[key], direction)].append({
                'key': key, 'label': labels[key], 'direction': direction,
                'prefix': values[index - warmup:index], 'second': values[index],
                'suffix': values[index + 1:index + 1 + specification['followup_limit']]})
    rng = np.random.default_rng(specification['seed'])
    selected, counts = [], {}
    for (label, direction), values in sorted(groups.items()):
        count = min(len(values), specification['cases_per_class_per_direction'])
        indices = sorted(rng.choice(len(values), size=count, replace=False))
        chosen = [values[index] for index in indices]
        selected.extend(chosen)
        counts[f'{label}_{direction}'] = {'available': len(values), 'selected': count}
    return selected, counts


def controlled_trial(case, parameters, repeat=1, gap=.2, fraction=1., seed=0):
    """Remap clocks coherently; preserve source equality, arrays and original provenance."""
    maps = method_maps(parameters)
    key, label = case['key'], case['label']
    prefix = case['prefix']
    clock_origin = prefix[0]['event']['source_id'][1]
    prefix_end = (prefix[-1]['event']['source_id'][1] - clock_origin) / 1e9 + 1.
    for value in prefix:
        stamp = (value['event']['source_id'][1] - clock_origin) / 1e9 + 1.
        source = (value['event']['source_id'][0], round(stamp * 1e9))
        for voxel_map in maps.values():
            voxel_map.update(**value['frame'], timestamp_sec=stamp, source_id=source)
    initial = {name: int(np.argmax(voxel_map.get_probabilities(key)))
               for name, voxel_map in maps.items()}
    second = case['second']
    rng = np.random.default_rng(seed)
    order = rng.permutation(len(second['frame']['points']))
    count = max(1, int(np.ceil(len(order) * fraction)))
    frame = subset(second['frame'], order[:count])
    weights = np.clip(frame['reliability'], 0., 1.)
    input_probability = None
    if weights.sum(dtype=np.float64) > 1e-9:
        p = VoxelMap.softmax(frame['logits'])
        if p.ndim == 1:
            p = np.tile(p, (len(weights), 1))
        input_probability = (np.sum(weights[:, None] * p, axis=0)
                             / weights.sum(dtype=np.float64))
    second_stamp = prefix_end + gap
    source = (second['event']['source_id'][0], round(second_stamp * 1e9))
    sums = dict.fromkeys(METHODS, 0.)
    for index in range(repeat):
        for name, voxel_map in maps.items():
            voxel_map.update(**frame, timestamp_sec=second_stamp + index * .2, source_id=source)
            sums[name] += voxel_map.last_effective_updates.get(key, (0., None))[0]
    rows, curves = [], []
    trackers = {name: Recovery(label) for name in METHODS}
    perturbation = {}
    for name, voxel_map in maps.items():
        probability = voxel_map.get_probabilities(key)
        perturbation[name] = {
            'after_class': int(np.argmax(probability)),
            'after_reference_probability': float(probability[label]),
            'after_max_probability': float(np.max(probability)),
            'after_evidence': float(np.sum(voxel_map.voxels[key]['alpha'])
                                    - voxel_map.K * voxel_map.evidence_prior)}
        # A final duplicate call can clear the updates dictionary. Read input
        # probabilities from the identical arrays, not from method output.
        if sums[name] > 0:
            trackers[name].observe(tuple(second['event']['source_id']), input_probability,
                                   perturbation[name]['after_class'], second_stamp)
    # All repeat conditions reserve the same 1.8s interval before later frames.
    # Thus a higher repeat count does not move the recovery endpoint.
    for index, value in enumerate(case['suffix'], start=1):
        stamp = second_stamp + 1.8 + (
            value['event']['source_id'][1] - second['event']['source_id'][1]) / 1e9
        source = (value['event']['source_id'][0], round(stamp * 1e9))
        for name, voxel_map in maps.items():
            voxel_map.update(**value['frame'], timestamp_sec=stamp, source_id=source)
            effective = voxel_map.last_effective_updates.get(key)
            probability = voxel_map.get_probabilities(key)
            prediction = int(np.argmax(probability))
            if effective is not None:
                trackers[name].observe(tuple(value['event']['source_id']), effective[1],
                                       prediction, stamp)
            curves.append({'method': name, 'later_actual_sources': index,
                           'reference_probability': float(probability[label]),
                           'correct': prediction == label})
    for name, tracker in trackers.items():
        rows.append({
            'method': name, 'initial_correct': initial[name] == label,
            **perturbation[name], 'second_injected': sums[name],
            'second_correct': perturbation[name]['after_class'] == label,
            'second_input_matches_reference': int(np.argmax(input_probability)) == label
            if input_probability is not None else None,
            'second_input_reference_probability': float(input_probability[label])
            if input_probability is not None else None,
            'sampled_points': count, 'sampled_quality': float(np.mean(weights)),
            'later_available_sources': len(case['suffix']),
            'effective_distinct_sources_including_second': len(tracker.seen),
            'correct_input_sources_including_second': tracker.correct_inputs,
            'max_correct_input_streak': tracker.max_input_streak,
            'first_correct_source': tracker.first_correct,
            'first_stable_source': tracker.first_stable,
            'ever_reverted': tracker.reverted, 'stable_at_end': tracker.stable_at_end,
            'insufficient_distinct_sources': len(tracker.seen) < 6,
            'final_correct': int(np.argmax(maps[name].get_probabilities(key))) == label})
    return rows, curves


def stress_summary(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[(row['family'], row['level'], row['direction'], row['method'])].append(row)
    summary = []
    for (family, level, direction, method), values in sorted(groups.items()):
        initialized = [r for r in values
                       if r['initial_correct'] == (direction == 'correct_to_wrong')]
        summary.append({
            'family': family, 'level': level, 'direction': direction, 'method': method,
            'cases': len(values), 'expected_initial_state': len(initialized),
            'sampled_input_keeps_expected_direction': sum(
                r['second_input_matches_reference'] == (direction == 'wrong_to_correct')
                for r in values),
            'zero_sampled_budget': sum(
                r['second_input_matches_reference'] is None for r in values),
            'second_correct': sum(r['second_correct'] for r in values),
            'second_correct_rate': mean_or_none([r['second_correct'] for r in values]),
            'flip_from_correct': sum(not r['second_correct'] for r in initialized)
            if direction == 'correct_to_wrong' else None,
            'flip_rate_given_initial_correct': mean_or_none(
                [not r['second_correct'] for r in initialized])
            if direction == 'correct_to_wrong' else None,
            'mean_second_injected': mean_or_none([r['second_injected'] for r in values]),
            'mean_reference_probability_after_second': mean_or_none(
                [r['after_reference_probability'] for r in values]),
            'stable_at_end': sum(r['stable_at_end'] for r in values),
            'insufficient_distinct_sources': sum(
                r['insufficient_distinct_sources'] for r in values),
            'final_correct': sum(r['final_correct'] for r in values),
            'ever_reverted': sum(r['ever_reverted'] for r in values)})
    return summary


def benchmark(run_directory, reference_directory, output, specification_path):
    run_directory, reference_directory = Path(run_directory).resolve(), Path(reference_directory)
    output = Path(output)
    specification = json.loads(Path(specification_path).read_text())
    metadata = json.loads((reference_directory / 'reference_metadata.json').read_text())
    trace = run_directory / 'fusion_trace'
    parameters = json.loads((trace / 'parameters.json').read_text())
    if metadata['input'] != str(run_directory):
        raise ValueError('Reference is bound to another recording')
    if parameters.get('evidence_decay', 1.) != 1.:
        raise ValueError('Benchmark requires the recorded no-decay static configuration')
    for name in ('ontology_profile', 'voxel_size'):
        if parameters[name] != metadata[name]:
            raise ValueError(f'Reference {name} mismatch')
    if output.exists() and any(output.iterdir()):
        raise ValueError('Existing outputs are preserved; choose an empty output directory')
    output.mkdir(parents=True, exist_ok=True)
    with np.load(reference_directory / 'reference_labels.npz', allow_pickle=False) as data:
        keys = [tuple(k) for k in data['voxel_keys'][data['valid_mask']]]
        labels = dict(zip(keys, map(int, data['class_ids'][data['valid_mask']])))
        distances = dict(zip(keys, map(
            float, data['mean_surface_distance_m'][data['valid_mask']])))
    profile = open_profile(parameters['ontology_profile'])
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    recording = json.loads((run_directory / 'result.json').read_text())['recording']
    times = {v['name']: v['sim_sec'] for v in recording['motion_observation']['checkpoints']}
    boundaries = {'history': times['turn_back'], 'returned': times['return_stop'],
                  'primary_end': times['complete'],
                  'end': max(e['processed_sim_sec'] for e in events)}
    maps, snapshots, observations = method_maps(parameters), {}, defaultdict(list)
    cumulative = dict.fromkeys(METHODS, 0.)
    seen_sources = defaultdict(set)
    observation_count = prune_count = 0
    for event in events:
        for phase, boundary in boundaries.items():
            if phase not in snapshots and event['processed_sim_sec'] > boundary:
                snapshots[phase] = {m: reference_metrics(v, labels, profile.classes)
                                    for m, v in maps.items()}
        if event['event'] == 'prune':
            for voxel_map in maps.values():
                voxel_map.prune(event['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                                dynamic_ttl_sec=parameters.get('dynamic_voxel_ttl_sec', 0),
                                stale_ttl_sec=parameters.get('voxel_ttl_sec', 0),
                                center=event['center'],
                                max_distance_m=parameters.get('voxel_prune_radius_m', 0),
                                max_count=parameters.get('voxel_max_count', 0))
            prune_count += 1
            continue
        if event['event'] != 'observation':
            raise ValueError(f'Unsupported event: {event["event"]}')
        frame = read_frame(trace, event, profile.K)
        for method, voxel_map in maps.items():
            voxel_map.update(**frame, timestamp_sec=event['observation_ns'] / 1e9,
                             source_id=tuple(event['source_id']))
            cumulative[method] += sum(e for e, _ in voxel_map.last_effective_updates.values())
        for key, indices in voxel_groups(frame, parameters['voxel_size']).items():
            if key not in labels or tuple(event['source_id']) in seen_sources[key]:
                continue
            local = subset(frame, indices)
            weights = np.clip(local['reliability'], 0., 1.)
            if weights.sum() <= 1e-9:
                continue
            p = VoxelMap.softmax(local['logits'])
            if p.ndim == 1:
                p = np.tile(p, (len(weights), 1))
            probability = np.sum(weights[:, None] * p, axis=0) / weights.sum()
            observations[key].append({'event': event, 'frame': local,
                                      'input_correct': int(np.argmax(probability)) == labels[key]})
            seen_sources[key].add(tuple(event['source_id']))
        observation_count += 1
        if observation_count % 25 == 0:
            print(f'Six-method natural replay: {observation_count} frames', flush=True)
    for phase in boundaries:
        if phase not in snapshots:
            snapshots[phase] = {m: reference_metrics(v, labels, profile.classes)
                                for m, v in maps.items()}
    quality, quality_rows = quality_audit(
        observations, labels, profile.classes, specification['quality_bin_edges'])
    distance_subsets = {}
    for tolerance in specification['reference_distance_subsets_m']:
        selected = {key: label for key, label in labels.items() if distances[key] <= tolerance}
        distance_subsets[str(tolerance)] = {m: reference_metrics(v, selected, profile.classes)
                                            for m, v in maps.items()}
    cases, case_counts = find_cases(observations, labels, specification)
    stress_rows, curve_rows, provenance = [], [], []
    settings = ([('duplicates', float(n), n, .2, 1.)
                 for n in specification['duplicate_counts']]
                + [('gap', float(gap), 1, gap, 1.) for gap in specification['gap_seconds']]
                + [('density', float(f), 1, .2, f) for f in specification['point_fractions']])
    for index, case in enumerate(cases):
        key = case['key']
        identity = {'case': index, 'voxel_x': int(key[0]), 'voxel_y': int(key[1]),
                    'voxel_z': int(key[2]), 'class': profile.classes[case['label']],
                    'direction': case['direction']}
        provenance.append({**identity, 'warmup': [v['event'] for v in case['prefix']],
                           'second': case['second']['event'],
                           'followups': [v['event'] for v in case['suffix']]})
        for family, level, repeat, gap, fraction in settings:
            rows, curves = controlled_trial(case, parameters, repeat, gap, fraction,
                                            specification['seed'] + index)
            condition = {**identity, 'family': family, 'level': level}
            stress_rows.extend({**condition, **row} for row in rows)
            curve_rows.extend({**condition, **row} for row in curves)
        if (index + 1) % 20 == 0:
            print(f'Controlled transitions: {index + 1}/{len(cases)} cases', flush=True)
    stress = stress_summary(stress_rows)
    result = {
        'scope': 'single-record offline feasibility; controlled replay, '
                 'partial reference candidates',
        'input': str(run_directory), 'reference': str(reference_directory.resolve()),
        'classes': list(profile.classes), 'recorded_parameters': parameters,
        'observations': observation_count, 'prunes': prune_count, 'independent_recordings': 1,
        'reference_voxels': len(labels), 'excluded_reference_voxels': metadata['excluded_voxels'],
        'methods': {
            'full': 'Actual VoxelMap with recorded static configuration.',
            'old_quality': 'Only restore min(sum(r), max_frame_evidence).',
            'no_source_identity': 'Omit source identity at map call; '
                                  'use bounded cloud-time support.',
            'unbounded_interval': 'Only restore the unbounded source-interval rule.',
            'source_frame_average': 'Common r-weighted within-frame probabilities; equal unique '
                                    'source-frame weights; no total-evidence cap; exclude prior.',
            'quality_frame_average': 'Same within-frame probabilities; mean(r) frame weights; '
                                     'no total-evidence cap; exclude prior.'},
        'phase_boundaries': boundaries, 'natural_snapshots': snapshots,
        'cumulative_pre_cap_injected': cumulative,
        'quality_audit': quality, 'nearer_surface_subsets': distance_subsets,
        'case_selection_counts': case_counts, 'controlled_case_count': len(cases),
        'stress': stress, 'specification': specification,
        'strict_semantic_gt': False, 'independent_test_set': False,
        'navigation_evaluated': False,
        'limitations': [
            'Reference is an unverified local geometry proxy; '
            'labels enter evaluation/selection only.',
            'Three-input warmup and transformed schedules are controlled trials, '
            'not natural paths.',
            'Only recorded later unique-source arrays are used; '
            'no copied frame becomes a new source.',
            'The same source recording and voxels contribute multiple cases/levels; '
            'no independence '
            'or statistical significance is claimed.',
            'Nearer-surface subsets do not constitute new labels or independently verified truth.',
            'Averaging baselines share source handling and within-frame aggregation, '
            'but intentionally '
            'retain history without the Dirichlet concentration cap.',
            'Feasibility evidence does not establish superiority '
            'on independent scenes or hardware.']}
    write_rows(output / 'quality_observations.csv.gz', quality_rows)
    write_rows(output / 'stress_trials.csv.gz', stress_rows)
    write_rows(output / 'stress_curves.csv.gz', curve_rows)
    write_rows(output / 'stress_summary.csv', stress)
    (output / 'case_provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')
    (output / 'experiment_spec.json').write_text(json.dumps(specification, indent=2) + '\n')
    (output / 'feasibility_summary.json').write_text(
        json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    plot_results(output, result)
    write_report(output, result)
    return result


def plot_results(output, result):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.7), constrained_layout=True)
    colors = plt.get_cmap('tab10').colors
    for index, method in enumerate(METHODS):
        rows = [r for r in result['stress'] if r['family'] == 'duplicates'
                and r['direction'] == 'correct_to_wrong' and r['method'] == method]
        axes[0].plot([r['level'] for r in rows],
                     [r['flip_rate_given_initial_correct'] for r in rows], 'o-',
                     color=colors[index], label=method)
        rows = [r for r in result['stress'] if r['family'] == 'gap'
                and r['direction'] == 'correct_to_wrong' and r['method'] == method]
        axes[1].plot([r['level'] for r in rows],
                     [r['flip_rate_given_initial_correct'] for r in rows], 'o-',
                     color=colors[index], label=method)
    axes[0].set(xlabel='Same-source projection count', ylabel='Correct-to-wrong flip rate',
                title='Controlled repeated projection')
    axes[1].set(xlabel='Remapped source gap (s)', ylabel='Correct-to-wrong flip rate',
                title='Controlled gap then wrong input')
    quality = result['quality_audit']
    names = list(quality)
    x = np.arange(len(names))
    axes[2].bar(x - .18, [quality[n]['mean_quality_correct']
                          if quality[n]['mean_quality_correct'] is not None else np.nan
                          for n in names],
                width=.36, label='Reference-correct inputs')
    axes[2].bar(x + .18, [quality[n]['mean_quality_wrong']
                          if quality[n]['mean_quality_wrong'] is not None else np.nan
                          for n in names],
                width=.36, label='Reference-wrong inputs')
    axes[2].set(xticks=x, xticklabels=names, ylabel='Mean quality score',
                title='Recorded input quality diagnostic')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(fontsize=6)
    fig.suptitle('Single recording; controlled schedules and geometric label candidates')
    fig.savefig(output / 'feasibility_curves.png', dpi=160)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5), constrained_layout=True)
    for index, method in enumerate(METHODS):
        rows = [r for r in result['stress'] if r['family'] == 'gap'
                and r['direction'] == 'wrong_to_correct' and r['method'] == method]
        axes[0].plot([r['level'] for r in rows], [r['second_correct_rate'] for r in rows],
                     'o-', color=colors[index], label=method)
        axes[1].plot([r['level'] for r in rows],
                     [r['stable_at_end'] / r['cases'] for r in rows],
                     'o-', color=colors[index], label=method)
    axes[0].set(xlabel='Remapped source gap (s)', ylabel='Immediate reference restoration rate',
                title='Correct input after wrong initialization')
    axes[1].set(xlabel='Remapped source gap (s)', ylabel='Stable-at-end rate over ALL cases',
                title='Limited recorded followups; insufficient cases retained')
    for ax in axes:
        ax.grid(alpha=.2)
        ax.legend(fontsize=7)
    fig.suptitle('Recovery tradeoff: constrained updates also limit immediate correction')
    fig.savefig(output / 'recovery_tradeoff.png', dpi=160)
    plt.close(fig)


def write_report(output, result):
    lines = ['# 融合方案论文可行性预实验', '',
             f'输入：`{result["input"]}`。参考：`{result["reference"]}`。', '',
             f'实际完整回放 {result["observations"]} 帧、{result["prunes"]} 次剪枝，'
             f'固定局部参考候选 {result["reference_voxels"]} 个；'
             f'受控转换样本 {result["controlled_case_count"]} 个。', '',
             '## 方法与匹配条件', '']
    lines.extend(f'- `{name}`：{description}' for name, description in result['methods'].items())
    lines += ['', '四组融合消融共享记录配置、源数据与剪枝；两组帧平均按定义不设历史总证据'
              '限幅，并剔除先验。帧内分布都使用相同可靠度加权后验，避免点数平均引入额外差异。', '',
              '## 原记录终点', '',
              '| 方法 | 一致/参考 | chair | table | 参考NLL |',
              '| --- | ---: | ---: | ---: | ---: |']
    for method, values in result['natural_snapshots']['end'].items():
        objects = []
        for name in ('chair', 'table'):
            counts = values['by_class'].get(name)
            objects.append(f'{counts["correct"]}/{counts["reference"]}' if counts else '未覆盖类别')
        lines.append(f'| {method} | {values["correct"]}/{values["reference"]} | '
                     f'{objects[0]} | {objects[1]} | {values["reference_NLL_on_covered"]:.4f} |')
    lines += ['', '一致率、IoU、NLL/Brier均针对局部几何候选，不是严格真值精度。'
              '覆盖率和每类统计另列在 JSON，未覆盖不当作正确先验。', '',
              '## 输入质量核验', '', '| 类别 | 正确输入均值 | 错误输入均值 | 质量AUROC |',
              '| --- | ---: | ---: | ---: |']
    for name, values in result['quality_audit'].items():
        lines.append(f'| {name} | {values["mean_quality_correct"]} | '
                     f'{values["mean_quality_wrong"]} | {values["quality_AUROC"]} |')
    lines += ['', '质量分数是排序指标而非正确概率；AUROC 0.5表示该样本中无排序区分。'
              '这是相关的逐帧体素观测，不能当独立实验次数。', '',
              '## 压力测试与恢复', '',
              '选取每体素同一方向连续3个不同源输入后首次相反输入的片段；选择依据输入与'
              '参考的一致性，不依据任何方法是否胜出。各类别/方向最多32个，固定种子抽样。'
              '正确→错误与错误→正确两个方向都保留。', '',
              '同源复制1/3/10次、空窗0.2/5/30/60秒、原始点集嵌套抽样25%/50%/100%。'
              '只变时刻或取子集，源身份相等关系与顺序保留，原始身份留在 provenance。'
              '时刻重排属于受控实验，不称新的实采记录；所有重复档均留相同的1.8秒后续间隔。', '',
              '恢复段取相反输入之后最多24个实际不同源观测，保留其中错误输入。稳定要求'
              '连续6个有效不同源地图判断正确；观察不足和未纠正都保留。摘要包含各组实际'
              '初始状态分母，不能把不满足初始化的样本默认为正确。点集抽样可能改变帧内'
              '后验，因此逐样本记录抽样后输入是否仍保持原方向，不把不同点数下的输入'
              '自动当成相同错误强度。', '']
    lookup = {(r['family'], r['level'], r['direction'], r['method']): r for r in result['stress']}
    maximum_repeat = max(result['specification']['duplicate_counts'])
    maximum_gap = max(result['specification']['gap_seconds'])
    lines += ['| 条件 | 完整方案被改错 | 对应消融被改错 |', '| --- | ---: | ---: |']
    for family, level, ablation, title in (
            ('duplicates', maximum_repeat, 'no_source_identity', f'同源错误投影{maximum_repeat}次'),
            ('gap', maximum_gap, 'unbounded_interval', f'空窗{maximum_gap:g}秒后错误输入')):
        a = lookup.get((family, level, 'correct_to_wrong', 'full'))
        b = lookup.get((family, level, 'correct_to_wrong', ablation))
        if a and b:
            lines.append(f'| {title} | {a["flip_from_correct"]}/'
                         f'{a["expected_initial_state"]} | {b["flip_from_correct"]}/'
                         f'{b["expected_initial_state"]} |')
    lines += ['', '消融用于定位规则作用，不等于证明优于所有现有方法。正确处理源身份的'
              '平均基线也抵抗重复输入，应与完整方案并列比较。', '',
              '![可行性曲线](feasibility_curves.png)', '',
              '![恢复取舍](recovery_tradeoff.png)', '',
              '## 评价边界与复现', '',
              '表面距离0.01/0.02/0.03米以内的候选子集另行报告，只是参考敏感性分析，'
              '不能替代独立真值核验。仅一条历史记录，不计算跨体素显著性或将压力档当独立重复。', '',
              '限制一次错误输入的影响也限制一次正确输入的快速恢复；恢复图和观察不足'
              '数量必须与抗污染结果一起报告。本记录中完整方案的最终参考一致率较高，'
              '但参考NLL未领先，不能宣称所有精度与置信度指标都更优。', '',
              '入口：`python3 -m semantic_mapping.offline.fusion_feasibility_benchmark RUN '
              '--reference REF --output NEW_EMPTY_DIR '
              '--spec config/benchmark/fusion_feasibility.json`。'
              '源码目录运行，需 NumPy/SciPy/Matplotlib；Ctrl+C中止，已有结果不覆盖。', '',
              '主要产物：`feasibility_summary.json`、固定 `experiment_spec.json`、'
              '`case_provenance.json`、逐观测质量CSV、逐样本压力CSV和恢复曲线CSV。', '',
              '本轮检验离线机制、受控抗污染与有限实采恢复片段；未执行新导航/硬件。'
              '正式语义收益仍需要独立核验标签和独立测试采集。', '']
    (output / 'README.md').write_text('\n'.join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--spec', type=Path, required=True)
    args = parser.parse_args()
    result = benchmark(args.run_directory, args.reference, args.output, args.spec)
    print(json.dumps({'output': str(args.output),
                      'controlled_cases': result['controlled_case_count'],
                      'natural_end': result['natural_snapshots']['end'],
                      'quality_audit': result['quality_audit']}, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()

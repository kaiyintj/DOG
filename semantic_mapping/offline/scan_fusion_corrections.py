"""Inspect natural correction candidates against a partial geometric reference."""

import argparse
from collections import Counter
import csv
import gzip
import json
from pathlib import Path

import numpy as np

from semantic_mapping.offline.fusion_mechanism_probe import make_map, read_frame
from semantic_mapping.offline.prepare_fusion_reference import transform_points
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap


METHODS = ('current_fusion', 'probability_average', 'reliability_average')


class ProbabilityAverage:
    """Keep a point-probability average for a fixed spatial inspection domain."""

    def __init__(self, class_count, voxel_size, keys, weighted=False):
        self.K = class_count
        self.voxel_size = voxel_size
        self.keys = set(keys)
        self.weighted = weighted
        self.sums = {}
        self.weights = {}

    def update(self, frame):
        """Accumulate actual posterior probabilities; labels never enter this call."""
        probabilities = VoxelMap.softmax(frame['logits'])
        for index, point in enumerate(frame['points']):
            key = tuple(np.floor(point / self.voxel_size).astype(int))
            if key not in self.keys:
                continue
            weight = float(np.clip(frame['reliability'][index], 0., 1.)) if self.weighted else 1.
            if weight <= 1e-9:
                continue
            probability = probabilities[index] if probabilities.ndim == 2 else probabilities
            self.sums[key] = self.sums.get(key, np.zeros(self.K)) + weight * probability
            self.weights[key] = self.weights.get(key, 0.) + weight

    def get_probabilities(self, key):
        """Use a uniform distribution for unobserved inspection voxels."""
        if key not in self.sums:
            return np.ones(self.K) / self.K
        return self.sums[key] / self.weights[key]

    def covered(self, key):
        """Distinguish an unobserved prior from an actual class prediction."""
        return key in self.weights


def initial_states(maps, keys, labels):
    """Capture errors on the same reference domain before the recorded maneuver."""
    states = {}
    for key, label in zip(keys, labels):
        methods = {}
        for name, voxel_map in maps.items():
            probability = voxel_map.get_probabilities(key)
            covered = (key in voxel_map.voxels if name == 'current_fusion'
                       else voxel_map.covered(key))
            methods[name] = {'covered': covered, 'prediction': int(np.argmax(probability)),
                             'true_probability': float(probability[label]),
                             'wrong': covered and int(np.argmax(probability)) != label}
        states[key] = methods
    return states


class CorrectionTracker:
    """Count distinct positive-update sources and subsequent stable class predictions."""

    def __init__(self, label, initial, followups=5):
        self.label = int(label)
        self.initial = initial
        self.followups = followups
        self.seen = set()
        self.sources = 0
        self.correct_input_sources = 0
        self.input_correct_streak = 0
        self.max_correct_input_streak = 0
        self.streak = {name: 0 for name in METHODS}
        self.stable_at = {name: None for name in METHODS}
        self.last_prediction = {name: value['prediction'] for name, value in initial.items()}

    def observe(self, source, input_probability, predictions):
        """Require the first correct update plus five later distinct-source updates."""
        if source in self.seen:
            return False
        self.seen.add(source)
        self.sources += 1
        input_correct = int(np.argmax(input_probability)) == self.label
        self.correct_input_sources += int(input_correct)
        self.input_correct_streak = self.input_correct_streak + 1 if input_correct else 0
        self.max_correct_input_streak = max(
            self.max_correct_input_streak, self.input_correct_streak)
        for name, prediction in predictions.items():
            self.last_prediction[name] = prediction
            self.streak[name] = self.streak[name] + 1 if prediction == self.label else 0
            if self.streak[name] >= self.followups + 1 and self.stable_at[name] is None:
                self.stable_at[name] = self.sources
        return True

    @property
    def common_initial_error(self):
        """Identify the identical initially covered-and-wrong cohort across methods."""
        return all(value['wrong'] for value in self.initial.values())

    @property
    def eligible(self):
        """Require enough actual later sources and at least one correct input argmax."""
        return self.sources >= self.followups + 1 and self.correct_input_sources > 0

    @property
    def sustained_input(self):
        """Distinguish sustained correct inputs from occasional correct argmaxes."""
        return self.max_correct_input_streak >= self.followups + 1


def tracker_summary(trackers, class_names):
    """Keep distinct cohort denominators, unseen cases and unsuccessful corrections."""
    values = list(trackers.values())
    common = [value for value in values if value.common_initial_error]
    current = [value for value in values if value.initial['current_fusion']['wrong']]
    methods = {}
    for name in METHODS:
        own = [value for value in values if value.initial[name]['wrong']]
        methods[name] = {
            'initial_wrong': len(own), 'not_reobserved': sum(value.sources == 0 for value in own),
            'fewer_than_six_later_sources': sum(0 < value.sources < 6 for value in own),
            'any_correct_new_input': sum(value.correct_input_sources > 0 for value in own),
            'eligible': sum(value.eligible for value in own),
            'sustained_correct_input': sum(value.sustained_input for value in own),
            'stable_then_reverted': sum(
                value.stable_at[name] is not None and value.last_prediction[name] != value.label
                for value in own),
            'stable_correct_at_end': sum(
                value.stable_at[name] is not None and value.last_prediction[name] == value.label
                for value in own),
        }
    by_class = {}
    for label, name in enumerate(class_names):
        own = [value for value in current if value.label == label]
        shared = [value for value in common if value.label == label]
        if own or shared:
            by_class[name] = {'current_initial_wrong': len(own),
                              'current_eligible': sum(value.eligible for value in own),
                              'current_sustained_input': sum(
                                  value.sustained_input for value in own),
                              'common_initial_wrong': len(shared),
                              'common_eligible': sum(value.eligible for value in shared)}
    return {
        'current_initial_wrong': len(current), 'common_initial_wrong': len(common),
        'common_reobserved': sum(value.sources > 0 for value in common),
        'common_with_correct_input': sum(value.correct_input_sources > 0 for value in common),
        'common_eligible': sum(value.eligible for value in common),
        'common_sustained_input': sum(value.sustained_input for value in common),
        'common_object_eligible': sum(
            value.eligible and class_names[value.label] in ('chair', 'table') for value in common),
        'common_object_sustained_input': sum(
            value.sustained_input and class_names[value.label] in ('chair', 'table')
            for value in common),
        'current_eligible': sum(value.eligible for value in current),
        'methods': methods, 'by_class': by_class,
    }


def write_candidates(output, trackers, matrix, voxel_size, class_names,
                     filename='correction_candidates.csv'):
    """Export all current or common initial errors, including noneligible samples."""
    rows = []
    for key, tracker in sorted(trackers.items()):
        if not tracker.initial['current_fusion']['wrong'] and not tracker.common_initial_error:
            continue
        world = transform_points((np.asarray(key) + .5) * voxel_size, matrix)
        rows.append({'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                     'world_x': float(world[0]), 'world_y': float(world[1]),
                     'world_z': float(world[2]), 'reference_class': class_names[tracker.label],
                     'common_initial_error': tracker.common_initial_error,
                     'new_sources': tracker.sources,
                     'correct_input_sources': tracker.correct_input_sources,
                     'max_correct_input_streak': tracker.max_correct_input_streak,
                     'sustained_correct_input': tracker.sustained_input,
                     'eligible': tracker.eligible,
                     **{f'{name}_initial_class': class_names[tracker.initial[name]['prediction']]
                        for name in METHODS},
                     **{f'{name}_stable_at_source': tracker.stable_at[name] for name in METHODS},
                     **{f'{name}_last_class': class_names[tracker.last_prediction[name]]
                        if tracker.last_prediction[name] >= 0 else 'uncovered'
                        for name in METHODS}})
    fields = list(rows[0]) if rows else ['voxel_x', 'voxel_y', 'voxel_z', 'reference_class']
    with (output / filename).open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    return rows


def plot_samples(output, rows, roi, recording, run_directory):
    """Show sample locations alongside the recorded pre-motion and return views."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from PIL import Image

    fig, axes = plt.subplots(1, 3, figsize=(14, 4.5), constrained_layout=True)
    configurations = ((False, '#999999', 'Insufficient later evidence'),
                      (True, '#2075b4', 'Preliminary geometric candidate'))
    for eligible, color, label in configurations:
        selected = [row for row in rows if row['eligible'] == eligible]
        axes[0].scatter([row['world_x'] for row in selected], [row['world_y'] for row in selected],
                        s=12, c=color, label=f'{label} ({len(selected)})')
    axes[0].set(xlim=(roi[0], roi[3]), ylim=(roi[1], roi[4]),
                xlabel='World x (m)', ylabel='World y (m)', title='Initial current-fusion errors')
    axes[0].set_aspect('equal')
    axes[0].legend(fontsize=7)
    checkpoints = recording['motion_observation']['checkpoints']
    for ax, name in zip(axes[1:], ('before_motion', 'return_stop')):
        checkpoint = next(value for value in checkpoints if value['name'] == name)
        path = run_directory / checkpoint['view'] if checkpoint.get('view') else None
        if path is not None and path.exists():
            ax.imshow(np.asarray(Image.open(path)))
        ax.set_title(f'{name}: stage image, not pointwise annotation')
        ax.axis('off')
    fig.suptitle('Natural correction sample inspection: geometric reference candidates')
    fig.savefig(output / 'correction_sample_preview.png', dpi=160)
    plt.close(fig)


def scan(run_directory, reference_directory, output):
    """Replay unmodified inputs; label candidates remain in the evaluation layer."""
    run_directory = Path(run_directory).resolve()
    reference_directory, output = Path(reference_directory).resolve(), Path(output).resolve()
    metadata = json.loads((reference_directory / 'reference_metadata.json').read_text())
    if metadata['input'] != str(run_directory):
        raise ValueError('Reference is bound to a different recorded map frame')
    with np.load(reference_directory / 'reference_labels.npz', allow_pickle=False) as data:
        mask = data['valid_mask']
        keys = [tuple(value) for value in data['voxel_keys'][mask]]
        labels = data['class_ids'][mask].astype(int)
        matrix = data['world_from_odom']
    if not keys:
        raise ValueError('No valid local geometric reference candidates')
    output.mkdir(parents=True, exist_ok=True)
    if any((output / name).exists() for name in (
            'correction_scan.json', 'correction_candidates.csv', 'correction_history.csv.gz')):
        raise ValueError('Existing scan outputs are preserved; use a new output directory')
    recording = json.loads((run_directory / 'result.json').read_text())['recording']
    checkpoints = {value['name']: value['sim_sec']
                   for value in recording['motion_observation']['checkpoints']}
    history_end = post_start = checkpoints['turn_back']
    clear_start, primary_end = checkpoints['return_stop'], checkpoints['complete']
    if not checkpoints['before_motion'] < history_end < clear_start < primary_end:
        raise ValueError('Recorded correction-stage times must increase')
    trace = run_directory / 'fusion_trace'
    parameters = json.loads((trace / 'parameters.json').read_text())
    if parameters['ontology_profile'] != metadata['ontology_profile']:
        raise ValueError('Reference ontology does not match the recorded trace')
    if parameters['voxel_size'] != metadata['voxel_size']:
        raise ValueError('Reference voxel size does not match the recorded trace')
    profile = open_profile(parameters['ontology_profile'])
    current = make_map(parameters)
    maps = {'current_fusion': current,
            'probability_average': ProbabilityAverage(profile.K, current.voxel_size, keys),
            'reliability_average': ProbabilityAverage(profile.K, current.voxel_size, keys, True)}
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    observation_count = 0
    initial = None
    clear_initial = None
    windows = {}
    phase_counts = Counter()
    fields = ['window', 'frame', 'source_camera', 'source_ns', 'processed_sec',
              'voxel_x', 'voxel_y', 'voxel_z', 'reference_class', 'input_prediction',
              'input_true_probability', 'effective_injection', 'new_source_index',
              *[f'{name}_prediction' for name in METHODS],
              *[f'{name}_true_probability' for name in METHODS]]
    with gzip.open(output / 'correction_history.csv.gz', 'wt', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for event in events:
            stamp = event['processed_sim_sec']
            if initial is None and stamp > history_end:
                initial = initial_states(maps, keys, labels)
                for name in ('primary', 'extended'):
                    windows[name] = {key: CorrectionTracker(label, initial[key])
                                     for key, label in zip(keys, labels)
                                     if any(value['wrong'] for value in initial[key].values())}
            if clear_initial is None and stamp > clear_start:
                clear_initial = initial_states(maps, keys, labels)
                windows['clear_hold'] = {
                    key: CorrectionTracker(label, clear_initial[key])
                    for key, label in zip(keys, labels)
                    if any(value['wrong'] for value in clear_initial[key].values())}
            if event['event'] == 'prune':
                current.prune(event['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                              dynamic_ttl_sec=parameters.get('dynamic_voxel_ttl_sec', 0),
                              stale_ttl_sec=parameters.get('voxel_ttl_sec', 0),
                              center=event['center'],
                              max_distance_m=parameters.get('voxel_prune_radius_m', 0),
                              max_count=parameters.get('voxel_max_count', 0))
                for name, trackers in windows.items():
                    start = clear_start if name == 'clear_hold' else post_start
                    if stamp > start and (name == 'extended' or stamp <= primary_end):
                        for key, tracker in trackers.items():
                            if key not in current.voxels:
                                tracker.streak['current_fusion'] = 0
                                tracker.last_prediction['current_fusion'] = -1
                continue
            if event['event'] != 'observation':
                raise ValueError(f'Unsupported fusion event: {event["event"]}')
            frame = read_frame(trace, event, profile.K)
            current.update(**frame, timestamp_sec=event['observation_ns'] / 1e9,
                           source_id=tuple(event['source_id']))
            for name in METHODS[1:]:
                maps[name].update(frame)
            observation_count += 1
            if stamp <= history_end:
                phase_counts['history_frames'] += 1
            elif stamp <= clear_start:
                phase_counts['return_maneuver_frames'] += 1
            elif stamp <= primary_end:
                phase_counts['clear_hold_frames'] += 1
            else:
                phase_counts['navigation_extension_frames'] += 1
            if stamp >= post_start:
                for key, (effective, input_probability) in current.last_effective_updates.items():
                    if not any(key in trackers for trackers in windows.values()):
                        continue
                    probabilities = {name: voxel_map.get_probabilities(key)
                                     for name, voxel_map in maps.items()}
                    predictions = {name: int(np.argmax(value))
                                   for name, value in probabilities.items()}
                    for name, trackers in windows.items():
                        start = clear_start if name == 'clear_hold' else post_start
                        if (key not in trackers or stamp <= start
                                or (name != 'extended' and stamp > primary_end)):
                            continue
                        tracker = trackers[key]
                        if not tracker.observe(tuple(event['source_id']), input_probability,
                                               predictions):
                            continue
                        writer.writerow({
                            'window': name, 'frame': event['file'],
                            'source_camera': event['source_id'][0],
                            'source_ns': event['source_id'][1],
                            'processed_sec': stamp, 'voxel_x': key[0], 'voxel_y': key[1],
                            'voxel_z': key[2], 'reference_class': profile.classes[tracker.label],
                            'input_prediction': profile.classes[int(np.argmax(input_probability))],
                            'input_true_probability': float(input_probability[tracker.label]),
                            'effective_injection': effective, 'new_source_index': tracker.sources,
                            **{f'{method}_prediction': profile.classes[value]
                               for method, value in predictions.items()},
                            **{f'{method}_true_probability': float(value[tracker.label])
                               for method, value in probabilities.items()}})
            if observation_count % 25 == 0:
                print(f'Sequence scan: {observation_count} observations', flush=True)
    if initial is None:
        raise ValueError('Trace did not reach the recorded history endpoint')
    summaries = {name: tracker_summary(trackers, profile.classes)
                 for name, trackers in windows.items()}
    rows = write_candidates(output, windows['primary'], matrix,
                            current.voxel_size, profile.classes)
    write_candidates(output, windows['extended'], matrix, current.voxel_size, profile.classes,
                     filename='navigation_extension_candidates.csv')
    plot_samples(output, rows, metadata['roi_world_xyz'], recording, run_directory)
    specification = {'history_end_processed_sec': history_end,
                     'post_start_processed_sec': post_start,
                     'primary_end_processed_sec': primary_end,
                     'clear_hold_start_processed_sec': clear_start,
                     'extended_end_processed_sec': max(
                         event['processed_sim_sec'] for event in events),
                     'phase_source': 'recorded turn_back / return_stop / complete checkpoints; '
                                     'clear_hold captures its own initially-wrong cohort',
                     'stable_definition': 'first correct positive update plus five subsequent '
                                          'distinct-source positive updates remaining correct',
                     'required_correct_streak': 6,
                     'eligibility': 'initially wrong, >=6 distinct positive-update later sources, '
                                    '>=1 later weighted input argmax matches reference',
                     'sustained_input': 'six consecutive later distinct-source effective inputs '
                                        'have the reference class as argmax',
                     'phase_selection_uses_method_outcomes': False}
    (output / 'sequence_spec.json').write_text(json.dumps(specification, indent=2) + '\n')
    result = {
        'scope': 'natural_sample_readiness_against_partial_geometry_candidates',
        'input': str(run_directory), 'reference': str(reference_directory),
        'reference_voxels': len(keys), 'observations_replayed': observation_count,
        'phase_frame_counts': dict(phase_counts), 'sequence': specification,
        'primary': summaries['primary'], 'clear_hold': summaries['clear_hold'],
        'extended': summaries['extended'],
        'primary_common_candidates_found': summaries['primary']['common_eligible'] > 0,
        'primary_common_object_candidates_found': summaries['primary'][
            'common_object_eligible'] > 0,
        'primary_sustained_object_input_found': summaries['primary'][
            'common_object_sustained_input'] > 0,
        'strict_semantic_gt_ready': False, 'formal_correction_experiment_ready': False,
        'method_definitions': {
            'current_fusion': 'actual VoxelMap, source identity and recorded prune events; '
                              'no decay',
            'probability_average': 'all point probabilities averaged in inspection voxels',
            'reliability_average': 'all recorded point probabilities weighted by recorded '
                                   'reliability'},
        'limitations': metadata['limitations'] + [
            'Average controls retain history; this scan is cohort inspection, '
            'not a formal ablation.',
            'The old evidence-update control has not been evaluated in this scan.',
            'Extended window includes navigation observations, not a held clear-view protocol.',
            'run_04 is one retained successful acquisition, not an independent test set.'],
    }
    (output / 'correction_scan.json').write_text(
        json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    with (output / 'README.md').open('a') as stream:
        stream.write('\n## 真实输入纠错样本检查\n\n'
                     f'连续回放 {observation_count} 帧。历史段到 {history_end} s，'
                     f'回看段 {post_start}–{primary_end} s，包含实际转向；'
                     f'另单独检查 {clear_start}–{primary_end} s 停留段，'
                     '使用它自己的初始错误集合。'
                     '阶段来自记录，不按结果切分。\n\n'
                     f'当前融合初始错误 {summaries["primary"]["current_initial_wrong"]} 个；'
                     f'三种方法共同初始错误 '
                     f'{summaries["primary"]["common_initial_wrong"]} 个；'
                     f'主后段共同具备足够新源且有正确输入的候选 '
                     f'{summaries["primary"]["common_eligible"]} 个，'
                     f'其中椅子/桌子 '
                     f'{summaries["primary"]["common_object_eligible"]} 个。\n\n'
                     f'连续六次正确输入的共同候选 '
                     f'{summaries["primary"]["common_sustained_input"]} 个。\n\n'
                     '纠正稳定性要求首次恢复正确后，再有五个不同源的正有效更新仍保持正确，'
                     '共六次连续正确更新；重复源不增加计数。没有再观察、观察不足、仍错误均保留。\n\n'
                     '逐体素候选和历史见 '
                     'correction_candidates.csv / correction_history.csv.gz；'
                     '分方法、分类型、停留段与导航延长段结果见 correction_scan.json。'
                     '平均法用于检查共同初始错误，不是完整旧算法对照。\n\n'
                     '![样本位置与视图](correction_sample_preview.png)\n\n'
                     '当前参考仍是几何候选，正式纠错实验未就绪；'
                     '导航延长段不能替代规定的清晰'
                     '持有观察。不能据本扫描声称准确率、真实纠错收益或总体成功率。\n')
    return result


def main():
    """Inspect a prepared local reference without relaunching the simulation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = scan(args.run_directory, args.reference, args.output)
    print(json.dumps({name: result[name] for name in (
        'primary_common_candidates_found', 'primary_common_object_candidates_found',
        'strict_semantic_gt_ready', 'formal_correction_experiment_ready',
        'primary', 'clear_hold', 'extended')},
        indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()

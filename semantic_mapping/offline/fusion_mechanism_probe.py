"""Run controlled evidence probes on recorded inputs, without ROS or navigation."""

import argparse
from collections import defaultdict
import csv
import gzip
import json
from pathlib import Path

import numpy as np

from semantic_mapping.runtime.voxel_map import VoxelMap


FRACTIONS = (0.25, 0.5, 1.0)
REPEATS = (1, 3, 10)
GAPS = (5.0, 30.0, 60.0)


class UnboundedIntervalMap(VoxelMap):
    """Restore only ecbb89d's unbounded interval rule for an offline control."""

    def _evidence_interval_scale(self, elapsed_sec):
        elapsed_sec = max(float(elapsed_sec), 0.0)
        if elapsed_sec <= 0.0:
            return 0.0
        steps = elapsed_sec / self.evidence_decay_reference_sec
        if self.evidence_decay >= 1.0:
            return steps
        if self.evidence_decay <= 0.0:
            return 1.0
        return float(-np.expm1(np.log(self.evidence_decay) * steps)
                     / (1.0 - self.evidence_decay))


def make_map(parameters, map_type=VoxelMap):
    """Use recorded fusion parameters with a shared static, no-decay setting."""
    names = ('voxel_size', 'evidence_prior', 'evidence_strength',
             'evidence_decay_reference_sec', 'max_frame_evidence',
             'max_total_evidence', 'source_history_size', 'uncertainty_entropy_weight')
    arguments = {name: parameters[name] for name in names if name in parameters}
    weight_limit = parameters.get('max_observation_weight', 0)
    if weight_limit > 0:
        arguments['max_observation_weight'] = weight_limit
    return map_type(K=parameters['num_classes'], evidence_decay=1.0, **arguments)


def read_frame(trace, event, class_count):
    """Read the three semantic-fusion arrays, retaining recorded point indices."""
    with np.load(trace / event['file'], allow_pickle=False) as stored:
        frame = {name: np.asarray(stored[name], dtype=np.float32)
                 for name in ('points', 'reliability', 'logits')}
    count = len(frame['points'])
    if (frame['points'].shape != (count, 3)
            or frame['reliability'].shape != (count,)
            or frame['logits'].shape not in ((count, class_count), (class_count,))
            or not all(np.isfinite(array).all() for array in frame.values())):
        raise ValueError(f"Invalid fusion arrays: {event['file']}")
    return frame


def subset(frame, indices):
    """Keep semantic values aligned when selecting recorded points."""
    return {name: array if name == 'logits' and array.ndim == 1 else array[indices]
            for name, array in frame.items()}


def voxel_groups(frame, voxel_size):
    """Group with the same float32 coordinate conversion as VoxelMap.update."""
    groups = defaultdict(list)
    for index, key in enumerate(np.floor(frame['points'] / voxel_size).astype(int)):
        groups[tuple(key)].append(index)
    return {key: np.asarray(indices) for key, indices in groups.items()}


def budgets(frame, groups, support_limit):
    """Calculate the paired quality rules, including zero-reliability points."""
    result = {}
    for key, indices in groups.items():
        weights = np.clip(frame['reliability'][indices], 0.0, 1.0)
        count = len(indices)
        weight = float(np.sum(weights, dtype=np.float64))
        quality = weight / count
        result[key] = {'points': count, 'mean_quality': quality,
                       'new_budget': min(count, support_limit) * quality,
                       'old_budget': min(weight, support_limit)}
    return result


def update_recorded(voxel_map, frame, event):
    """Feed actual recorded source identity and acquisition time into the map."""
    voxel_map.update(**frame, timestamp_sec=event['observation_ns'] / 1e9,
                     source_id=tuple(event['source_id']))


def location(event, key):
    """Identify one recorded frame, source and voxel in a CSV row."""
    return {'frame': event['file'], 'camera': event['source_id'][0],
            'source_ns': event['source_id'][1], 'cloud_ns': event['observation_ns'],
            'voxel_x': int(key[0]), 'voxel_y': int(key[1]), 'voxel_z': int(key[2])}


def injection(voxel_map, key):
    """Read effective evidence before alpha rescaling, excluding evidence_strength."""
    return voxel_map.last_effective_updates.get(key, (0.0, None))[0]


def quality_probe(frame, event, parameters, seed):
    """Compare initial injections and the old budget on nested per-voxel samples."""
    template = make_map(parameters)
    groups = voxel_groups(frame, template.voxel_size)
    rng = np.random.default_rng(seed)
    permutations = {key: rng.permutation(indices) for key, indices in groups.items()}
    rows = []
    for fraction in FRACTIONS:
        selected = {key: indices[:max(1, int(np.ceil(len(indices) * fraction)))]
                    for key, indices in permutations.items()}
        indices = np.concatenate(list(selected.values())) if selected else np.array([], dtype=int)
        sampled = subset(frame, indices)
        voxel_map = make_map(parameters)
        update_recorded(voxel_map, sampled, event)
        values = budgets(frame, selected, voxel_map.max_frame_evidence)
        for key, value in values.items():
            effective = injection(voxel_map, key)
            rows.append({**location(event, key), 'fraction': fraction,
                         'original_points': len(groups[key]), **value,
                         'current_injected': effective,
                         'budget_error': abs(effective - value['new_budget'])})
    return rows


def duplicate_probe(frame, event, parameters):
    """Probe repeated projections at full reference support, plus new coverage."""
    current, control = make_map(parameters), make_map(parameters)
    keys = voxel_groups(frame, current.voxel_size)
    totals = [defaultdict(float), defaultdict(float)]
    first = {}
    rows = []
    # Twice the reference period avoids short-interval rounding at the boundary.
    # Source identity stays constant in the input. Only the control omits it at
    # the map call, so each projection is admitted at the point-cloud time.
    step = 2 * current.evidence_decay_reference_sec
    for index in range(max(REPEATS)):
        stamp = event['observation_ns'] / 1e9 + index * step
        current.update(**frame, timestamp_sec=stamp, source_id=tuple(event['source_id']))
        control.update(**frame, timestamp_sec=stamp, source_id=None)
        for arm, voxel_map in enumerate((current, control)):
            for key, (effective, _) in voxel_map.last_effective_updates.items():
                totals[arm][key] += effective
        if index == 0:
            first = dict(totals[0])
        if index + 1 in REPEATS:
            for key in first:
                rows.append({**location(event, key), 'repeats': index + 1,
                             'projection_step_sec': step, 'first_injected': first[key],
                             'current_last_injected': injection(current, key),
                             'current_cumulative': totals[0][key],
                             'no_identity_cumulative': totals[1][key],
                             'current_alpha_sum': float(np.sum(current.voxels[key]['alpha'])),
                             'no_identity_alpha_sum': float(np.sum(control.voxels[key]['alpha']))})
    # Split along voxel boundaries: a repeated source must still admit previously
    # unseen space. This tests the spatial scope of deduplication on actual points.
    positive = [key for key in keys if key in first]
    coverage = {'expected': 0, 'accepted': 0}
    if len(positive) >= 2:
        split = len(positive) // 2
        partial = make_map(parameters)
        update_recorded(partial, subset(frame, np.concatenate(
            [keys[key] for key in positive[:split]])), event)
        partial.update(**subset(frame, np.concatenate(
            [keys[key] for key in positive[split:]])),
            timestamp_sec=event['observation_ns'] / 1e9 + step,
            source_id=tuple(event['source_id']))
        coverage = {'expected': len(positive) - split,
                    'accepted': len(partial.last_effective_updates)}
    return rows, coverage


def gap_probe(before, before_event, after, after_event, parameters):
    """Shift a real distinct-source pair together in time, keeping arrays fixed."""
    if before_event['source_id'][0] != after_event['source_id'][0]:
        raise ValueError('Gap probes require pairs from the same camera')
    if before_event['source_id'] == after_event['source_id']:
        raise ValueError('Gap probes require two distinct recorded source images')
    template = make_map(parameters)
    after_values = budgets(after, voxel_groups(after, template.voxel_size),
                           template.max_frame_evidence)
    rows = []
    for gap in GAPS:
        shift_ns = (int(before_event['source_id'][1]) + round(gap * 1e9)
                    - int(after_event['source_id'][1]))
        shifted = dict(after_event)
        shifted['source_id'] = [after_event['source_id'][0],
                                after_event['source_id'][1] + shift_ns]
        shifted['observation_ns'] = after_event['observation_ns'] + shift_ns
        shifted['processed_sim_sec'] = after_event['processed_sim_sec'] + shift_ns / 1e9
        if shifted['observation_ns'] <= before_event['observation_ns']:
            raise ValueError('Shifted acquisition times must stay increasing')
        current = make_map(parameters)
        control = make_map(parameters, UnboundedIntervalMap)
        common = None
        for voxel_map in (current, control):
            update_recorded(voxel_map, before, before_event)
            common = set(voxel_map.voxels) & set(after_values)
            # One common, no-deletion prune inside the empty interval. These
            # isolated trials do not replay trajectory-dependent spatial pruning.
            voxel_map.prune((before_event['observation_ns'] + shifted['observation_ns']) / 2e9)
            update_recorded(voxel_map, after, shifted)
        for key in sorted(common):
            budget = after_values[key]['new_budget']
            if budget <= 1e-9:
                continue
            rows.append({**location(after_event, key), 'before_frame': before_event['file'],
                         'gap_sec': gap, 'shift_ns': shift_ns,
                         'shifted_source_ns': shifted['source_id'][1],
                         'shifted_cloud_ns': shifted['observation_ns'],
                         'shifted_processed_sec': shifted['processed_sim_sec'],
                         'new_budget': budget, 'current_injected': injection(current, key),
                         'unbounded_injected': injection(control, key),
                         'current_ratio': injection(current, key) / budget,
                         'unbounded_ratio': injection(control, key) / budget,
                         'current_alpha_sum': float(np.sum(current.voxels[key]['alpha'])),
                         'unbounded_alpha_sum': float(np.sum(control.voxels[key]['alpha']))})
    return rows


def grouped_means(rows, axis, fields):
    """Aggregate raw rows or weighted chunk means over frame-voxel probes."""
    grouped = defaultdict(list)
    for row in rows:
        grouped[row[axis]].append(row)
    result = []
    for value, group in sorted(grouped.items()):
        counts = [row.get('voxel_probes', 1) for row in group]
        result.append({axis: value, 'voxel_probes': sum(counts),
                       **{field: float(np.average([row[field] for row in group], weights=counts))
                          for field in fields}})
    return result


def write_table(path, rows):
    """Append one bounded chunk, keeping full-recording memory use small."""
    if rows:
        existing = path.exists()
        with gzip.open(path, 'at' if existing else 'wt', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            if not existing:
                writer.writeheader()
            writer.writerows(rows)


def plot_summary(output, summary):
    """Plot measured mechanism quantities with a noninteractive backend."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2), constrained_layout=True)
    configurations = (
        ('quality', 'fraction', ('current_injected', 'old_budget'),
         ('Current rule', 'Old budget formula'), 'Point fraction', 'Mean initial contribution'),
        ('duplicates', 'repeats', ('current_ratio', 'no_identity_ratio'),
         ('Current rule', 'Identity omitted'),
         'Uses of the same source', 'Cumulative / first contribution'),
        ('gaps', 'gap_sec', ('current_ratio', 'unbounded_ratio'),
         ('Current rule', 'Unbounded interval'),
         'Source-image gap (s)', 'Reappearance / current budget'),
    )
    for ax, (name, axis, fields, labels, xlabel, ylabel) in zip(axes, configurations):
        rows = summary[name]
        for field, label in zip(fields, labels):
            ax.plot([row[axis] for row in rows], [row[field] for row in rows],
                    marker='o', linewidth=2, label=label)
        ax.set(xlabel=xlabel, ylabel=ylabel)
        ax.set_xticks([row[axis] for row in rows])
        ax.grid(alpha=.25)
        ax.legend(fontsize=8)
    axes[2].set_yscale('log')
    fig.suptitle('Controlled evidence probes on recorded inputs (no accuracy evaluation)')
    fig.savefig(output / 'mechanism_curves.png', dpi=180)
    plt.close(fig)


def run(run_directory, output, frames=12, seed=20261012):
    """Run bounded, fresh-map probes and write an explicit experiment manifest."""
    run_directory, output = Path(run_directory).resolve(), Path(output).resolve()
    trace = run_directory / 'fusion_trace'
    parameters = json.loads((trace / 'parameters.json').read_text())
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    observations = [event for event in events if event['event'] == 'observation']
    if len(observations) < 2 or frames < 0:
        raise ValueError('Need at least two observations and a nonnegative --frames value')
    if output.exists() and any(output.iterdir()):
        raise ValueError('Output must be a new or empty directory; existing results are preserved')
    output.mkdir(parents=True, exist_ok=True)
    count = len(observations) if frames == 0 else min(frames, len(observations))
    indices = np.unique(np.linspace(0, len(observations) - 1, count, dtype=int)).tolist()
    statistics = {'quality': [], 'duplicates': [], 'gaps': []}
    columns = {
        'quality': ('fraction', ('points', 'mean_quality', 'current_injected', 'old_budget')),
        'duplicates': ('repeats', ('current_ratio', 'no_identity_ratio')),
        'gaps': ('gap_sec', ('current_ratio', 'unbounded_ratio')),
    }
    valid = {'quality': True, 'duplicates': True, 'gaps': True}
    coverage = {'expected': 0, 'accepted': 0}
    pair_indices = []
    for number, index in enumerate(indices, 1):
        event = observations[index]
        frame = read_frame(trace, event, parameters['num_classes'])
        tables = {'quality': quality_probe(
            frame, event, parameters, np.random.SeedSequence([seed, index])),
            'duplicates': [], 'gaps': []}
        rows, spatial = duplicate_probe(frame, event, parameters)
        tables['duplicates'] = rows
        for row in rows:
            row['current_ratio'] = row['current_cumulative'] / row['first_injected']
            row['no_identity_ratio'] = row['no_identity_cumulative'] / row['first_injected']
        for name, value in spatial.items():
            coverage[name] += value
        if index + 1 < len(observations):
            next_event = observations[index + 1]
            following = read_frame(trace, next_event, parameters['num_classes'])
            tables['gaps'] = gap_probe(frame, event, following, next_event, parameters)
            pair_indices.append([index, index + 1])
        valid['quality'] &= all(row['budget_error'] < 1e-6 for row in tables['quality'])
        valid['duplicates'] &= all(abs(row['current_last_injected']) < 1e-9
                                   for row in rows if row['repeats'] > 1)
        valid['gaps'] &= all(abs(row['current_ratio'] - 1.0) < 1e-6
                             for row in tables['gaps'])
        for name, chunk in tables.items():
            write_table(output / f'{name}.csv.gz', chunk)
            statistics[name].extend(grouped_means(chunk, *columns[name]))
        print(f'Probe {number}/{len(indices)}: {event["file"]}', flush=True)

    checks = {
        'quality_budget_matches_runtime': bool(statistics['quality']) and valid['quality'],
        'duplicate_injections_are_zero': bool(statistics['duplicates']) and valid['duplicates'],
        'same_source_new_coverage_accepted': coverage['expected'] > 0
        and coverage['expected'] == coverage['accepted'],
        'gap_injection_is_one_budget': bool(statistics['gaps']) and valid['gaps'],
    }
    summary = {
        'scope': 'controlled_recorded_input_mechanism_probes_no_accuracy_or_navigation',
        'input': str(run_directory), 'recorded_observations': len(observations),
        'selected_observation_indices': indices, 'gap_pair_indices': pair_indices,
        'seed': seed, 'recorded_parameters': parameters,
        'overrides': {'evidence_decay': 1.0, 'ttl': 0, 'spatial_pruning': False},
        'trial_reset': 'fresh map for every frame/fraction, duplicate block and gap pair',
        'quality_control': 'min(sum(clipped reliability), max_frame_evidence); formula only',
        'duplicate_control': 'same logged source; source_id=None at VoxelMap call; '
                             'step=2*reference',
        'gap_control': 'real consecutive source pair; shift all second-frame clocks together; '
                       'restore only the ecbb89d unbounded interval formula',
        'sampling': 'uniform observation indices; nested seeded per-voxel ceil(N*fraction), '
                    'at least one point per occupied voxel; reliability is not recomputed',
        'statistical_unit': 'descriptive frame-voxel probes, not independent acquisitions',
        **{name: grouped_means(rows, *columns[name]) for name, rows in statistics.items()},
        'new_coverage': coverage, 'checks': checks, 'passed': all(checks.values()),
    }
    plot_summary(output, summary)
    (output / 'summary.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    (output / 'README.md').write_text(
        '# 融合证据机制预实验\n\n'
        f'输入：`{run_directory}`。原记录 {len(observations)} 帧，均匀选取 {len(indices)} 帧；'
        f'空窗使用 {len(pair_indices)} 对相邻真实源图像。seed={seed}。\n\n'
        '质量组每帧每个抽样比例均从空地图开始；逐体素嵌套抽样 25%/50%/100%，'
        '向上取整且每体素至少保留一点，因此实际比例见 CSV。可靠度和 logits 保持原值。'
        '旧预算为 min(sum(r), support_cap) 的公式对照，不是旧版本整图回放。\n\n'
        '重复组每帧从空地图开始，在固定的十次投影时间表上观察第 1/3/10 次；'
        '源身份保持不变，对照仅在地图调用处省略身份，投影间隔为两个参考周期，'
        '避开短间隔归一化。另以不相交体素验证同源新覆盖仍可进入地图。\n\n'
        '空窗组每对、每个间隔从空地图开始。使用真实相邻帧的不同源图像，'
        '将第二帧的源图、点云、处理时刻一起平移，使源图间隔为 5/30/60 秒。'
        '空窗中按共同时间剪枝，不删除体素；只统计前后都有正支持的体素。\n\n'
        '各组使用录制的融合参数，统一不衰减、无 TTL 和空间剪枝；详见 summary.json。'
        '有效贡献读取实际 VoxelMap.last_effective_updates，位于总 alpha 限幅之前，'
        '尚未乘 evidence_strength。原始轨迹、查询、导航和历史剪枝事件不在本实验范围内。\n\n'
        f'机制检查：**{"PASS" if summary["passed"] else "FAIL"}**。'
        '逐项结果见 summary.json；三份 CSV 为成对数值记录，图为描述性均值。\n\n'
        '![机制曲线](mechanism_curves.png)\n\n'
        '**解释边界：**这些是同一记录派生的受控探测，不是独立实验成功率，'
        '不包含体素真值、mIoU、实际纠错或导航收益；复制次数和空窗由实验人为控制。'
        '原始采集文件只读，输出没有复制或修改原始 NPZ。\n')
    return summary


def main():
    """Expose a source-tree command that does not require ROS or a rebuild."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--frames', type=int, default=12,
                        help='Uniformly selected frames; 0 uses all (default: 12)')
    parser.add_argument('--seed', type=int, default=20261012)
    args = parser.parse_args()
    result = run(args.run_directory, args.output, args.frames, args.seed)
    print(json.dumps({'passed': result['passed'], 'checks': result['checks'],
                      'output': str(args.output.resolve())}, indent=2, ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()

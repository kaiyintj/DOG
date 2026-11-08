"""Matched temporal-fusion comparisons on completed, fixed-reference recordings.

The runtime VoxelMap supplies the common accepted source/voxel observations and
spatial retention. Baselines receive its unchanged quality-weighted frame
posterior, but use their own temporal pooling rules. This isolates temporal
fusion; it is not a reproduction of a complete published mapping system.
"""

import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np

from semantic_mapping.offline.fusion_correction_ablation import Recovery
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.fusion_mechanism_probe import make_map, read_frame, voxel_groups
from semantic_mapping.runtime.semantic_profile import open_profile


METHODS = ('full', 'histogram', 'arithmetic', 'quality_weighted', 'rbu', 'geometric')
NAMES = dict(zip(METHODS, ('完整方法', '类别投票', '概率算术平均', '质量加权平均',
                          '递归贝叶斯更新', '概率几何平均')))
EPSILON = 1e-12
SOURCES = [
    'https://arxiv.org/html/2303.07836v2',
    'https://motion.cs.illinois.edu/papers/ICRA2024_Marques_OverconfidenceSemanticMapping.pdf',
]


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


class ClassicalPool:
    """Accumulate one common posterior per accepted source/voxel update."""

    def __init__(self, size, classes):
        self.count = np.zeros(size, dtype=np.int64)
        self.weight = np.zeros(size)
        self.votes = np.zeros((size, classes))
        self.probability_sum = np.zeros((size, classes))
        self.weighted_sum = np.zeros((size, classes))
        self.log_sum = np.zeros((size, classes))

    def observe(self, index, probability, quality):
        probability = np.asarray(probability, dtype=np.float64)
        probability = probability / probability.sum()
        self.count[index] += 1
        self.weight[index] += quality
        self.votes[index, int(probability.argmax())] += 1
        self.probability_sum[index] += probability
        self.weighted_sum[index] += quality * probability
        # Fixed numerical floor, not fitted on the evaluation labels. Both
        # multiplicative baselines use the same smoothed, normalized likelihood.
        smooth = np.maximum(probability, EPSILON)
        smooth /= smooth.sum()
        self.log_sum[index] += np.log(smooth)

    def reset(self, indices):
        for values in (self.count, self.weight, self.votes, self.probability_sum,
                       self.weighted_sum, self.log_sum):
            values[indices] = 0

    def probabilities(self, method):
        n = np.maximum(self.count, 1)[:, None]
        if method == 'histogram':
            result = self.votes / n
        elif method == 'arithmetic':
            result = self.probability_sum / n
        elif method == 'quality_weighted':
            result = self.weighted_sum / np.maximum(self.weight, EPSILON)[:, None]
        elif method in ('rbu', 'geometric'):
            value = self.log_sum if method == 'rbu' else self.log_sum / n
            result = np.exp(value - value.max(axis=1, keepdims=True))
            result /= result.sum(axis=1, keepdims=True)
        else:
            raise ValueError('Unknown classical fusion rule: ' + method)
        result[self.count == 0] = 1 / result.shape[1]
        return result


def evaluate(probability, covered, labels, classes):
    """Evaluate every method on exactly the same fixed reference/coverage mask."""
    p, true = probability[covered], labels[covered]
    pred = p.argmax(axis=1)
    if len(p) and (not np.isfinite(p).all() or np.any(p < 0)
                   or not np.allclose(p.sum(axis=1), 1., atol=1e-6)):
        raise ValueError('Invalid output probability distribution')
    wrong = pred != true
    by_class, ious = {}, []
    for c in sorted(set(labels.tolist())):
        intersection = int(np.sum((pred == c) & (true == c)))
        union = int(np.sum((pred == c) | (true == c)))
        iou = intersection / union if union else None
        by_class[classes[c]] = {'reference': int(np.sum(labels == c)),
                                'covered': int(np.sum(true == c)), 'correct': intersection,
                                'IoU_on_covered': iou}
        if iou is not None:
            ious.append(iou)
    return {
        'reference': len(labels), 'covered': len(p), 'correct': int(np.sum(~wrong)),
        'agreement_on_fixed_domain': float(np.sum(~wrong) / len(labels)) if len(labels) else None,
        'agreement_on_covered': float(np.mean(~wrong)) if len(p) else None,
        'reference_class_mean_IoU_on_covered': float(np.mean(ious)) if ious else None,
        'reference_NLL_on_covered': float(np.mean(-np.log(np.clip(
            p[np.arange(len(true)), true], EPSILON, 1.)))) if len(p) else None,
        'reference_Brier_on_covered': float(np.mean(np.sum(
            (p - np.eye(len(classes))[true]) ** 2, axis=1))) if len(p) else None,
        'wrong_max_probability_at_least_0_7': int(np.sum(wrong & (p.max(axis=1) >= .7))),
        'wrong_mean_max_probability': float(p[wrong].max(axis=1).mean()) if wrong.any() else None,
        'by_class': by_class,
    }


def recovery_group(rows):
    return {
        'count': len(rows), 'with_correct_input': sum(r['correct_sources'] > 0 for r in rows),
        'with_six_correct_sources': sum(r['correct_sources'] >= 6 for r in rows),
        'final_correct': sum(r['final_correct'] for r in rows),
        'stable_at_end': sum(r['stable_at_end'] for r in rows),
        'first_stable_seconds_among_final_stable': [r['first_stable_sec'] for r in rows
                                                  if r['stable_at_end']],
    }


def replay(run):
    run = Path(run).resolve()
    comparison, trace = run / 'comparison', run / 'fusion_trace'
    if json.loads((comparison / 'validation_status.json').read_text())['status'] != 'completed':
        raise ValueError('Original validation did not complete')
    if json.loads((comparison / 'validation_checks.json').read_text())['passed'] is not True:
        raise ValueError('Original validation checks did not pass')
    previous = json.loads((comparison / 'validation_summary.json').read_text())
    parameters = json.loads((trace / 'parameters.json').read_text())
    profile = open_profile(parameters['ontology_profile'])
    if parameters.get('evidence_decay', 1.) != 1. or parameters.get('voxel_ttl_sec', 0.) != 0.:
        raise ValueError('This matched comparison requires static no-decay/no-TTL inputs')
    if profile.dynamic_ids and parameters.get('dynamic_voxel_ttl_sec', 0.) > 0:
        raise ValueError('Class-dependent geometry removal is outside this comparison')
    phases = {p['phase']: float(p['sim_sec']) for p in previous['phases']}
    start, end = previous['primary_window']
    if not start < phases['transition_to_oblique'] < phases['transition_to_clear'] < phases['clear_2'] < end:
        raise ValueError('Unordered observation phases')
    with np.load(comparison / 'reference_labels.npz', allow_pickle=False) as a:
        keys = [tuple(map(int, k)) for k in a['voxel_keys'][a['valid_mask']]]
        labels = np.asarray(a['class_ids'][a['valid_mask']], dtype=int)
    if not keys:
        raise ValueError('No valid fixed reference voxels')
    if parameters['num_classes'] != profile.K:
        raise ValueError('Class count mismatch')
    vm = make_map(parameters)
    pool = ClassicalPool(len(keys), profile.K)
    index = {key: i for i, key in enumerate(keys)}
    trackers = {m: [Recovery(int(label)) for label in labels] for m in METHODS}
    snapshots, curves, predictions = {}, [], None
    probability = {m: np.full((len(keys), profile.K), 1 / profile.K) for m in METHODS}
    covered = np.zeros(len(keys), dtype=bool)
    ever_wrong = {m: np.zeros(len(keys), dtype=bool) for m in METHODS}
    ever_uncovered = {m: np.zeros(len(keys), dtype=bool) for m in METHODS}
    boundaries = {'after_reference': phases['transition_to_oblique'],
                  'after_unfavourable': phases['transition_to_clear'],
                  'stationary_recovery_start': phases['clear_2']}
    frames, delayed = 0, 0

    def refresh():
        nonlocal predictions, covered
        covered = np.array([key in vm.voxels for key in keys])
        for i, key in enumerate(keys):
            if covered[i]:
                probability['full'][i] = vm.get_probabilities(key)
        if not np.array_equal(covered, pool.count > 0):
            raise ValueError('Common observation/coverage bookkeeping disagrees')
        for m in METHODS[1:]:
            probability[m] = pool.probabilities(m)
        predictions = {m: np.where(covered, p.argmax(axis=1), -1)
                       for m, p in probability.items()}

    def sample(name, stamp):
        snapshots[name] = {'sim_sec': float(stamp),
                           'predictions': {m: pred.copy() for m, pred in predictions.items()},
                           'methods': {m: evaluate(p, covered, labels, profile.classes)
                                       for m, p in probability.items()}}

    refresh()
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    for event in events:
        t = event['processed_sim_sec']
        if not start <= t < end:
            continue
        for name, boundary in boundaries.items():
            if name not in snapshots and t >= boundary:
                sample(name, boundary)
        if event['event'] == 'prune':
            vm.prune(event['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                     dynamic_ttl_sec=parameters.get('dynamic_voxel_ttl_sec', 0.),
                     stale_ttl_sec=parameters.get('voxel_ttl_sec', 0.), center=event['center'],
                     max_distance_m=parameters.get('voxel_prune_radius_m', 0.),
                     max_count=parameters.get('voxel_max_count', 0))
            removed = [i for i, key in enumerate(keys) if pool.count[i] and key not in vm.voxels]
            pool.reset(removed)
        elif event['event'] == 'observation':
            frame = read_frame(trace, event, profile.K)
            source = tuple(event['source_id'])
            vm.update(**frame, timestamp_sec=event['observation_ns'] / 1e9, source_id=source)
            groups = voxel_groups(frame, vm.voxel_size)
            for key, (_, p) in vm.last_effective_updates.items():
                if key not in index:
                    continue
                weights = np.clip(frame['reliability'][groups[key]], 0., 1.)
                q = float(weights.sum(dtype=np.float64) / len(weights))
                pool.observe(index[key], p, q)
            frames += 1
        else:
            raise ValueError('Unsupported trace event: ' + event['event'])
        refresh()
        # The pollution window includes the outward transition, and is frozen
        # before return-view search, consistently for all three recordings.
        if 'after_reference' in snapshots and 'after_unfavourable' not in snapshots:
            for m in METHODS:
                initially_correct = snapshots['after_reference']['predictions'][m] == labels
                ever_wrong[m] |= initially_correct & (predictions[m] >= 0) & (predictions[m] != labels)
                ever_uncovered[m] |= initially_correct & (predictions[m] < 0)
        if 'stationary_recovery_start' in snapshots:
            for m in METHODS:
                for i, tracker in enumerate(trackers[m]):
                    tracker.set_prediction(int(predictions[m][i]))
            if event['event'] == 'observation':
                recovery = phases['clear_2']
                if event['observation_ns'] / 1e9 < recovery or source[1] / 1e9 < recovery:
                    delayed += 1
                else:
                    for key, (_, p) in vm.last_effective_updates.items():
                        if key in index:
                            i = index[key]
                            for m in METHODS:
                                trackers[m][i].observe(source, p, int(predictions[m][i]), t)
        if event['event'] == 'observation' and frames % 25 == 0:
            curves.append({'sim_sec': float(t), 'methods': {
                m: evaluate(p, covered, labels, profile.classes) for m, p in probability.items()}})
            print(f'{run.name}: {frames}/{previous["frames"]} matched frames', flush=True)
    if set(snapshots) != set(boundaries):
        raise ValueError('No events cross an observation boundary')
    sample('final', end)
    final = snapshots['final']['methods']
    checks = {'frame_count_matches_original': frames == previous['frames'],
              'reference_count_matches_original': len(keys) == previous['reference']['valid_candidate_voxels'],
              'common_coverage': all(v['covered'] == final['full']['covered'] for v in final.values()),
              'rbu_and_geometric_same_argmax': bool(np.array_equal(predictions['rbu'], predictions['geometric']))}
    # Read-only regression against already completed numerical results. Directory
    # renaming is allowed: no stored provenance path or original result is edited.
    for new, old in [('full', 'full'), ('arithmetic', 'source_frame_average'),
                     ('quality_weighted', 'quality_frame_average')]:
        a, b = final[new], previous['snapshots']['primary_end'][old]
        fields = ('reference', 'covered', 'correct', 'reference_NLL_on_covered',
                  'reference_Brier_on_covered', 'wrong_max_probability_at_least_0_7')
        # Previous average maps accumulate float32 alpha and subtract the prior
        # when reading probabilities. The independent float64 sums avoid that
        # cancellation; NLL magnifies tiny differences in very small likelihoods.
        checks[new + '_matches_original'] = all(
            a[field] == b[field] if a[field] is None or b[field] is None
            else bool(np.isclose(a[field], b[field], rtol=0., atol=(
                1e-4 if new != 'full' and field == 'reference_NLL_on_covered' else 5e-6)))
            for field in fields)
        if not checks[new + '_matches_original']:
            print('Original-result comparison:', new,
                  {field: {'new': a[field], 'original': b[field]} for field in fields}, flush=True)
    if not all(checks.values()):
        raise ValueError('Replay consistency failed: ' + str(checks))
    rows = []
    for m in METHODS:
        before = snapshots['after_reference']['predictions'][m]
        initial = snapshots['after_unfavourable']['predictions'][m]
        arrival = snapshots['stationary_recovery_start']['predictions'][m]
        for i, (key, label) in enumerate(zip(keys, labels)):
            tracker = trackers[m][i]
            rows.append({'method': m, 'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                         'class': profile.classes[label], 'index': i,
                         'initial_wrong': bool(initial[i] >= 0 and initial[i] != label),
                         'initially_correct_before_perturbation': bool(before[i] == label),
                         'correct_on_stationary_arrival': bool(arrival[i] == label),
                         'distinct_sources': len(tracker.seen), 'correct_sources': tracker.correct_inputs,
                         'max_correct_input_streak': tracker.max_input_streak,
                         'first_stable_sec': None if tracker.stable_sec is None else tracker.stable_sec - phases['clear_2'],
                         'stable_at_end': tracker.stable_at_end, 'ever_reverted': tracker.reverted,
                         'final_correct': bool(predictions[m][i] == label)})
    pollution, recovery_pairs = {}, {}
    for other in METHODS[1:]:
        a = snapshots['after_reference']['predictions']
        common = (a['full'] == labels) & (a[other] == labels)
        end_predictions = snapshots['after_unfavourable']['predictions']
        pollution[other] = {'common_initial_correct': int(common.sum())}
        for m in ('full', other):
            pollution[other][m] = {
                'ever_wrong': int(ever_wrong[m][common].sum()),
                'ever_uncovered': int(ever_uncovered[m][common].sum()),
                'wrong_at_end': int(np.sum(common & (end_predictions[m] >= 0)
                                           & (end_predictions[m] != labels)))}
        a = {m: {r['index']: r for r in rows if r['method'] == m and r['initial_wrong']}
             for m in ('full', other)}
        common = sorted(set(a['full']) & set(a[other]))
        recovery_pairs[other] = {}
        for cls in ('all', 'chair'):
            group = [i for i in common if cls == 'all' or profile.classes[labels[i]] == cls]
            supported = [i for i in group if a['full'][i]['correct_sources'] >= 6]
            new_errors = [i for i in group if a['full'][i]['initially_correct_before_perturbation']
                          and a[other][i]['initially_correct_before_perturbation']]
            recovery_pairs[other][cls] = {
                name: {m: recovery_group([a[m][i] for i in indices]) for m in a}
                for name, indices in [('all_common_errors', group),
                                      ('six_correct_sources', supported), ('newly_polluted', new_errors)]}
    # Keep all fixed-domain predictions and distributions for later inspection.
    arrays = {'voxel_keys': np.asarray(keys), 'class_ids': labels, 'covered': covered,
              **{m: p.copy() for m, p in probability.items()}}
    for value in snapshots.values():
        value['predictions'] = {m: pred.tolist() for m, pred in value['predictions'].items()}
    result = {'input': str(run), 'frames': frames, 'primary_window': [start, end],
              'reference': previous['reference'], 'phases': phases,
              'method_order': list(METHODS), 'snapshots': snapshots,
              'natural_pollution_paired': pollution, 'recovery_paired': recovery_pairs,
              'delayed_pre_recovery_frames_not_counted_as_new': delayed,
              'recovery_cohort_origin': 'transition_to_clear', 'checks': checks,
              'scope': 'Matched temporal fusion on a common quality-weighted front end and runtime admission; partial geometry reference'}
    return result, rows, curves, arrays


def report(results):
    lines = ['# 经典语义融合规则配对比较', '',
             '本批使用三条既有修复后记录；没有重新采集。各记录的参考域不同，逐条比较，不把体素或帧当独立重复。', '',
             '所有方法共享原始点、帧内质量加权类别分布、源身份接纳及几何剪枝。完整方法调用当前 VoxelMap；经典方法只替换跨源融合规则。',
             '这不是 SemanticFusion、IROS 鲁棒融合或 GLFS 的完整系统复现。', '',
             '类别投票为最大类别频率；算术平均为概率和/源数；质量加权平均按帧内平均可靠度加权；',
             'RBU 为均匀先验下逐类似然连乘；几何平均为似然连乘的源数次方根后归一化。',
             'RBU 与几何平均使用相同 1e-12 数值下限，按对数累计；两者最大类别理论相同，置信度可以不同。',
             'NLL 统一在 1e-12 截断；投票的未得票类别可为零，所以它的 NLL 对该下限敏感。并列类别按固定类别顺序取首项。', '',
             '原始标签及输入保持原样；局部几何参考尚未全部人工核验，不报告全场景精度、显著性或校准已通过。', '']
    for number, r in enumerate(results, 1):
        lines += [f'## 记录 {number}：{Path(r["input"]).name}', '',
                  f'融合帧 {r["frames"]}；局部参考 {r["reference"]["valid_candidate_voxels"]} 个；原结果复算检查全部通过。', '',
                  '| 方法 | 正确/参考 | chair正确/参考 | NLL↓ | Brier↓ | 高置信错误↓ |',
                  '|---|---:|---:|---:|---:|---:|']
        for m, v in r['snapshots']['final']['methods'].items():
            c = v['by_class'].get('chair', {'correct': 0, 'reference': 0})
            lines.append(f'| {NAMES[m]} | {v["correct"]}/{v["reference"]} | {c["correct"]}/{c["reference"]} | '
                         f'{v["reference_NLL_on_covered"]:.4f} | {v["reference_Brier_on_covered"]:.4f} | '
                         f'{v["wrong_max_probability_at_least_0_7"]} |')
        lines += ['', '自然污染在扰动转场前固定共同正确集合，统计到不利观察结束；恢复错误集合在不利段结束固定。',
                  '恢复只计静止返回后采集的新源，稳定要求六次不同有效源更新后地图连续正确。', '',
                  '| 配对方法 | 共同正确→曾错（完整/对照） | 共同初错chair | 有6个正确源chair | 其中最终稳定（完整/对照） |',
                  '|---|---:|---:|---:|---:|']
        for other in METHODS[1:]:
            p = r['natural_pollution_paired'][other]
            q = r['recovery_paired'][other]['chair']
            n = q['all_common_errors']['full']['count']
            a, b = q['six_correct_sources']['full'], q['six_correct_sources'][other]
            lines.append(f'| {NAMES[other]} | {p["full"]["ever_wrong"]}/{p["common_initial_correct"]} / '
                         f'{p[other]["ever_wrong"]}/{p["common_initial_correct"]} | {n} | {a["count"]} | '
                         f'{a["stable_at_end"]}/{b["stable_at_end"]} |')
        lines += ['', f'逐体素和完整概率见 `record_{number}/`。', '']
    lines += ['## 依据与复现', '',
              '- [IROS 2023：Robust Fusion](https://arxiv.org/html/2303.07836v2)',
              '- [ICRA 2024：Overconfidence](https://motion.cs.illinois.edu/papers/ICRA2024_Marques_OverconfidenceSemanticMapping.pdf)',
              '- `config/protocol.json` 固定比较范围、数值约定和源记录；`config/compare_classical_fusion.py` 保存本次代码。',
              '- `summary.json` 保存各批指标，`final_metrics.csv` 为汇总表，`comparison.png` 为比较图。',
              '- 与原报告复算：完整方法绝对容差5e-6；两个平均法NLL容差1e-4、其它项5e-6。新平均法为float64累加，旧实现为float32先验上累加后减先验，极小概率的差异会被NLL放大。此核验不证明方法优势。', '']
    return '\n'.join(lines)


def plot_comparison(results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    names = ['Ours', 'Voting', 'Arithmetic', 'Quality mean', 'RBU', 'Geometric']
    fields = [('agreement_on_fixed_domain', 'Fixed-reference agreement (higher is better)'),
              ('reference_NLL_on_covered', 'Reference NLL (lower is better)'),
              ('wrong_max_probability_at_least_0_7', 'High-confidence errors (lower is better)')]
    fig, axes = plt.subplots(1, 3, figsize=(17, 4.5), layout='constrained')
    x, width = np.arange(len(results)), .13
    for ax, (field, title) in zip(axes, fields):
        for j, (m, name) in enumerate(zip(METHODS, names)):
            ax.bar(x + (j - 2.5) * width,
                   [r['snapshots']['final']['methods'][m][field] for r in results], width, label=name)
        ax.set_xticks(x, [f'Record {i+1}' for i in range(len(results))])
        ax.set_title(title)
    axes[0].legend(ncol=2, fontsize=8)
    fig.suptitle('Matched temporal fusion | common quality-weighted front end | partial geometry reference')
    fig.savefig(output / 'comparison.png', dpi=180)
    plt.close(fig)


def compare(runs, output):
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError('Choose a new or empty output directory; existing results are preserved')
    output.mkdir(parents=True, exist_ok=True)
    (output / 'config').mkdir()
    shutil.copy2(__file__, output / 'config/compare_classical_fusion.py')
    repo = Path(__file__).resolve().parents[2]
    for name, command in [('source_head.txt', ['git', 'rev-parse', 'HEAD']),
                          ('source_status.txt', ['git', 'status', '--short', '--branch'])]:
        (output / 'config' / name).write_text(subprocess.check_output(command, cwd=repo, text=True))
    write_json(output / 'config/protocol.json', {
        'runs': [str(Path(r).resolve()) for r in runs], 'methods': METHODS,
        'common_input': 'unchanged recorded quality-weighted frame posterior',
        'common_admission_and_retention': 'runtime source/voxel admission and geometry pruning',
        'rbu_prior': 'uniform', 'likelihood_floor': EPSILON, 'nll_floor': EPSILON,
        'vote_smoothing': 'none', 'argmax_ties': 'first class in fixed ontology order',
        'error_cohort': 'transition_to_clear', 'recovery_inputs': 'both cloud and image acquired at or after clear_2',
        'high_confidence_threshold': .7, 'reference': 'reuse existing NPZ, no relabeling or selection by outcome',
        'original_result_absolute_tolerance': {'default': 5e-6, 'float64_mean_NLL_vs_float32_original': 1e-4},
        'references': SOURCES, 'created_at': datetime.now().isoformat()})
    write_json(output / 'run_status.json', {'status': 'running'})
    results, metrics_rows = [], []
    try:
        for number, run in enumerate(runs, 1):
            result, rows, curves, arrays = replay(run)
            directory = output / f'record_{number}'
            directory.mkdir()
            write_json(directory / 'summary.json', result)
            write_json(directory / 'curves.json', curves)
            write_rows(directory / 'recovery_voxels.csv', rows)
            np.savez_compressed(directory / 'final_probabilities.npz', **arrays)
            for m, value in result['snapshots']['final']['methods'].items():
                metrics_rows.append({'record': number, 'input': result['input'], 'method': m,
                                     **{k: v for k, v in value.items() if k != 'by_class'}})
            results.append(result)
        write_rows(output / 'final_metrics.csv', metrics_rows)
        write_json(output / 'summary.json', {'records': results, 'recordings': len(results),
                                           'matched_repeats_of_one_protocol': False})
        (output / 'README.md').write_text(report(results))
        plot_comparison(results, output)
        write_json(output / 'run_status.json', {'status': 'completed', 'recordings': len(results),
                                              'all_consistency_checks_passed': True})
    except BaseException as exc:
        write_json(output / 'run_status.json', {'status': 'failed', 'error': f'{type(exc).__name__}: {exc}'})
        raise
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', nargs='+', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    compare(args.runs, args.output)
    print('CLASSICAL_COMPARISON_COMPLETE', args.output / 'README.md', flush=True)


if __name__ == '__main__':
    main()

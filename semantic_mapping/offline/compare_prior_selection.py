"""Separate prior shrinkage from temporal evidence and evaluate selective risk.

Replays fixed recorded observations to recover concentration, checks all six
archived outputs, and adds a matched-prior readout to arithmetic averaging.
Reference labels enter evaluation only; no parameters are fitted.
"""

import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import subprocess
from zoneinfo import ZoneInfo

import numpy as np

from semantic_mapping.carla.carla_reliability import area_under_risk_coverage, binary_auroc
from semantic_mapping.offline.compare_classical_fusion import ClassicalPool, METHODS as ORIGINAL_METHODS, evaluate
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.fusion_mechanism_probe import make_map, read_frame, voxel_groups
from semantic_mapping.runtime.semantic_profile import open_profile


METHODS = ('full', 'full_evidence', 'arithmetic', 'arithmetic_matched')
NAMES = {'full': '完整方法（含先验）', 'full_evidence': '完整证据（去先验诊断）',
         'arithmetic': '算术平均', 'arithmetic_matched': '算术平均＋匹配先验/浓度'}
COVERAGES = (.1, .25, .5, .6, .75, .8, .9, 1.)
THRESHOLDS = (.5, .7, .9)
PROBABILITY_TOLERANCE = 5e-7


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def prior_readouts(alpha, prior, arithmetic):
    """Keep each voxel's full-method evidence mass; replace only its proportions."""
    alpha, arithmetic = np.asarray(alpha, dtype=float), np.asarray(arithmetic, dtype=float)
    if (alpha.ndim != 2 or alpha.shape != arithmetic.shape or prior <= 0
            or not np.isfinite(alpha).all() or not np.isfinite(arithmetic).all()
            or np.any(alpha < prior - 1e-7) or np.any(arithmetic < 0)
            or not np.allclose(arithmetic.sum(axis=1), 1., atol=1e-7, rtol=0)):
        raise ValueError('Invalid concentration or arithmetic probabilities')
    evidence = np.maximum(alpha - prior, 0.)
    mass = evidence.sum(axis=1)
    evidence_probability = np.full_like(alpha, 1. / alpha.shape[1])
    np.divide(evidence, mass[:, None], out=evidence_probability, where=mass[:, None] > 0)
    matched_alpha = prior + mass[:, None] * arithmetic
    probability = {'full': alpha / alpha.sum(axis=1, keepdims=True),
                   'full_evidence': evidence_probability, 'arithmetic': arithmetic.copy(),
                   'arithmetic_matched': matched_alpha / matched_alpha.sum(axis=1, keepdims=True)}
    if not np.allclose(matched_alpha.sum(axis=1), alpha.sum(axis=1), atol=1e-10, rtol=0):
        raise ValueError('Matched readout changed total concentration')
    return probability, mass, matched_alpha


def selective_curve(scores, correct):
    """Expected top-k errors, with uniform random selection inside exact score ties.

    Fractional retained counts are expectations, not label-informed tie breaking.
    Bounds describe the best/worst possible selections in the boundary tie group.
    """
    scores, correct = np.asarray(scores, dtype=float), np.asarray(correct, dtype=bool)
    if (scores.ndim != 1 or scores.shape != correct.shape or not np.isfinite(scores).all()):
        raise ValueError('Invalid selection scores or correctness labels')
    n = len(scores)
    if n == 0:
        return []
    order = np.argsort(-scores, kind='stable')
    sorted_scores, errors = scores[order], (~correct[order]).astype(int)
    starts = np.r_[0, np.flatnonzero(np.diff(sorted_scores) != 0) + 1]
    sizes = np.diff(np.r_[starts, n])
    group_errors = np.add.reduceat(errors, starts)
    errors_before = np.cumsum(group_errors) - group_errors
    chosen_in_group = np.arange(n) - np.repeat(starts, sizes) + 1
    expected_errors = np.repeat(errors_before, sizes) + chosen_in_group * np.repeat(group_errors / sizes, sizes)
    low_errors = np.repeat(errors_before, sizes) + np.maximum(
        0, chosen_in_group - np.repeat(sizes - group_errors, sizes))
    high_errors = np.repeat(errors_before, sizes) + np.minimum(chosen_in_group, np.repeat(group_errors, sizes))
    total_correct = int(correct.sum())
    return [{'retained': k, 'coverage': k / n, 'confidence_boundary': float(sorted_scores[k - 1]),
             'boundary_tie_size': int(np.repeat(sizes, sizes)[k - 1]),
             'expected_errors': float(expected_errors[k - 1]),
             'risk': float(expected_errors[k - 1] / k),
             'tie_risk_min': float(low_errors[k - 1] / k),
             'tie_risk_max': float(high_errors[k - 1] / k),
             'expected_correct': float(k - expected_errors[k - 1]),
             'correct_retention': float((k - expected_errors[k - 1]) / total_correct) if total_correct else None}
            for k in range(1, n + 1)]


def threshold_metrics(scores, correct, thresholds=THRESHOLDS):
    scores, correct = np.asarray(scores), np.asarray(correct, dtype=bool)
    n, total_correct, total_errors = len(scores), int(correct.sum()), int((~correct).sum())
    rows = []
    for threshold in thresholds:
        selected = scores >= threshold
        count = int(selected.sum())
        good, bad = int((selected & correct).sum()), int((selected & ~correct).sum())
        rows.append({'threshold': threshold, 'selected': count, 'selected_correct': good,
                     'selected_wrong': bad, 'coverage': count / n if n else None,
                     'selected_risk': bad / count if count else None,
                     'correct_retention': good / total_correct if total_correct else None,
                     'wrong_fraction_of_all': bad / n if n else None,
                     'wrong_retention': bad / total_errors if total_errors else None})
    return rows


def replay_concentration(source_run, archive_record):
    """Recover actual alpha and independently reproduce the archived common pool."""
    source_run, archive_record = Path(source_run), Path(archive_record)
    trace, comparison = source_run / 'fusion_trace', source_run / 'comparison'
    archived_summary = json.loads((archive_record / 'summary.json').read_text())
    previous = json.loads((comparison / 'validation_summary.json').read_text())
    parameters = json.loads((trace / 'parameters.json').read_text())
    if (json.loads((comparison / 'validation_status.json').read_text())['status'] != 'completed'
            or json.loads((comparison / 'validation_checks.json').read_text())['passed'] is not True):
        raise ValueError('Source validation is incomplete')
    if parameters.get('evidence_decay', 1.) != 1. or parameters.get('voxel_ttl_sec', 0.) != 0.:
        raise ValueError('This comparison requires recorded static, no-decay inputs')
    profile = open_profile(parameters['ontology_profile'])
    if profile.dynamic_ids and parameters.get('dynamic_voxel_ttl_sec', 0.) > 0:
        raise ValueError('Class-dependent geometry retention is outside this comparison')
    if profile.K != parameters['num_classes']:
        raise ValueError('Class count mismatch')
    with np.load(archive_record / 'final_probabilities.npz', allow_pickle=False) as stored:
        archived = {name: stored[name].copy() for name in stored.files}
    with np.load(comparison / 'reference_labels.npz', allow_pickle=False) as ref:
        if (not np.array_equal(ref['voxel_keys'][ref['valid_mask']], archived['voxel_keys'])
                or not np.array_equal(ref['class_ids'][ref['valid_mask']], archived['class_ids'])):
            raise ValueError('Archived and source reference domains differ')
    start, end = previous['primary_window']
    if [start, end] != archived_summary['primary_window']:
        raise ValueError('Archived and source windows differ')
    keys = [tuple(map(int, key)) for key in archived['voxel_keys']]
    index = {key: i for i, key in enumerate(keys)}
    vm, pool = make_map(parameters), ClassicalPool(len(keys), profile.K)
    frames, prunes = 0, 0
    for line in (trace / 'events.jsonl').read_text().splitlines():
        event = json.loads(line)
        if not start <= event['processed_sim_sec'] < end:
            continue
        if event['event'] == 'prune':
            vm.prune(event['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                     dynamic_ttl_sec=parameters.get('dynamic_voxel_ttl_sec', 0.),
                     stale_ttl_sec=parameters.get('voxel_ttl_sec', 0.), center=event['center'],
                     max_distance_m=parameters.get('voxel_prune_radius_m', 0.),
                     max_count=parameters.get('voxel_max_count', 0))
            pool.reset([i for i, key in enumerate(keys) if pool.count[i] and key not in vm.voxels])
            prunes += 1
        elif event['event'] == 'observation':
            frame = read_frame(trace, event, profile.K)
            vm.update(**frame, timestamp_sec=event['observation_ns'] / 1e9, source_id=tuple(event['source_id']))
            groups = voxel_groups(frame, vm.voxel_size)
            for key, (_, probability) in vm.last_effective_updates.items():
                if key in index:
                    weights = np.clip(frame['reliability'][groups[key]], 0., 1.)
                    quality = float(weights.sum(dtype=np.float64) / len(weights))
                    pool.observe(index[key], probability, quality)
            frames += 1
            if frames % 25 == 0:
                print(f'{source_run.name}: {frames}/{previous["frames"]} concentration replay', flush=True)
        else:
            raise ValueError('Unsupported event: ' + event['event'])
    covered = np.array([key in vm.voxels for key in keys])
    alpha = np.array([vm.voxels[key]['alpha'] if key in vm.voxels
                      else np.full(profile.K, vm.evidence_prior) for key in keys], dtype=float)
    checks = {'frame_count': frames == previous['frames'] == archived_summary['frames'],
              'archived_coverage': bool(np.array_equal(covered, archived['covered'])),
              'common_admission_coverage': bool(np.array_equal(covered, pool.count > 0))}
    reproduced = {'full': alpha / alpha.sum(axis=1, keepdims=True),
                  **{m: pool.probabilities(m) for m in ORIGINAL_METHODS if m != 'full'}}
    differences = {}
    for method, probability in reproduced.items():
        differences[method] = float(np.max(np.abs(probability[covered] - archived[method][covered]))) if covered.any() else 0.
        checks[method + '_probabilities'] = differences[method] <= PROBABILITY_TOLERANCE
        checks[method + '_argmax'] = bool(np.array_equal(
            probability[covered].argmax(axis=1), archived[method][covered].argmax(axis=1)))
    if not all(checks.values()):
        raise ValueError('Archive consistency failed: ' + str(checks) + '; differences=' + str(differences))
    probability, mass, matched_alpha = prior_readouts(alpha, vm.evidence_prior, reproduced['arithmetic'])
    positive = covered & (mass > 0)
    checks['full_prior_preserves_argmax'] = bool(np.array_equal(
        probability['full'][positive].argmax(axis=1), probability['full_evidence'][positive].argmax(axis=1)))
    checks['matched_prior_preserves_arithmetic_argmax'] = bool(np.array_equal(
        probability['arithmetic'][positive].argmax(axis=1), probability['arithmetic_matched'][positive].argmax(axis=1)))
    if not all(checks.values()):
        raise ValueError('Prior control consistency failed: ' + str(checks))
    arrays = {'voxel_keys': archived['voxel_keys'], 'class_ids': archived['class_ids'],
              'covered': covered, 'alpha': alpha, 'evidence_mass': mass,
              'arithmetic_matched_alpha': matched_alpha, 'accepted_source_count': pool.count,
              **probability}
    return {'input': str(source_run), 'archive_record': str(archive_record), 'frames': frames,
            'prunes': prunes, 'classes': list(profile.classes), 'parameters': parameters,
            'reference': archived_summary.get('reference', previous['reference']),
            'primary_window': [start, end], 'checks': checks, 'max_probability_differences': differences}, arrays


def analyze_record(result, arrays):
    covered, labels = arrays['covered'], arrays['class_ids']
    metrics, curves, selections, thresholds = {}, [], [], []
    for method in METHODS:
        probability = arrays[method]
        values = evaluate(probability, covered, labels, result['classes'])
        scores = probability[covered].max(axis=1)
        correct = probability[covered].argmax(axis=1) == labels[covered]
        curve = selective_curve(scores, correct)
        aurc = area_under_risk_coverage(scores, correct)
        if curve and not np.isclose(aurc, np.mean([r['risk'] for r in curve]), atol=1e-14, rtol=0):
            raise ValueError('Selection curve differs from existing tie-aware AURC')
        values.update({'correctness_AUROC': binary_auroc(scores, correct), 'discrete_AURC': aurc})
        metrics[method] = values
        curves += [{'method': method, **row} for row in curve]
        for coverage in COVERAGES:
            if curve:
                row = curve[int(np.ceil(coverage * len(curve))) - 1]
                selections.append({'method': method, 'requested_coverage': coverage, **row})
        thresholds += [{'method': method, **row} for row in threshold_metrics(scores, correct)]
    mass = arrays['evidence_mass'][covered]
    prior = result['parameters'].get('evidence_prior', 1.)
    prior_mass = len(result['classes']) * prior
    result.update({'metrics': metrics, 'selection_at_coverage': selections, 'thresholds': thresholds,
                   'concentration': {'min_evidence': float(mass.min()) if len(mass) else None,
                                     'mean_evidence': float(mass.mean()) if len(mass) else None,
                                     'max_evidence': float(mass.max()) if len(mass) else None,
                                     'mean_prior_fraction': float(np.mean(prior_mass / (prior_mass + mass))) if len(mass) else None}})
    return curves, selections, thresholds


def report(results, source_batch):
    lines = ['# 匹配先验/浓度与可信预测筛选对比', '',
             f'原批次：`{source_batch}`。本批逐帧回放三条既有记录取实际 alpha；原图像、标签、参数与原报告不改。', '',
             '## 协议与解释', '',
             '- 匹配对照：`p_matched=(a+S_full*p_arithmetic)/(K*a+S_full)`；逐体素与完整方法具有相同先验和总浓度，只替换证据类别比例。它是读取层诊断，不是完整新系统。',
             '- 四组都用最大类别概率排序；覆盖率指采信体素数/共同已覆盖参考体素数，不是空间建图覆盖。',
             '- 同分边界按组内随机选择的期望计数；小数是期望，不是使用标签优先挑正确体素。完整曲线及同分风险上下界保留在 CSV。',
             '- AURC 为 k=1..N 的期望错误率的离散均值，越低越好；AUROC 衡量正确预测是否排在错误预测之前，越高越好。AURC 同时受基础错误数量影响，需结合配对覆盖率和 AUROC。',
             '- 预定覆盖点 10/25/50/60/75/80/90/100%；阈值 0.5/0.7/0.9；NLL 截断 1e-12，多类别 Brier 不除以类别数。没有拟合、挑阈值或以测试标签选择浓度。',
             '- 原始局部几何参考尚未全部人工核验；三条记录不是同一协议的独立重复。此处没有显著性、校准已通过或跨场景泛化结论。', '']
    for i, result in enumerate(results, 1):
        lines += [f'## 记录 {i}：{Path(result["input"]).name}', '',
                  f'实际回放 {result["frames"]} 帧；六个原方法输出的最大绝对复算差：`{result["max_probability_differences"]}`；全部一致性检查通过。', '',
                  '| 方法 | 正确/覆盖 | NLL↓ | Brier↓ | 高置信错误≥0.7↓ | 正确性AUROC↑ | AURC↓ |',
                  '|---|---:|---:|---:|---:|---:|---:|']
        for method, m in result['metrics'].items():
            auc = '未定义' if m['correctness_AUROC'] is None else f'{m["correctness_AUROC"]:.5f}'
            aurc = '未定义' if m['discrete_AURC'] is None else f'{m["discrete_AURC"]:.5f}'
            lines.append(f'| {NAMES[method]} | {m["correct"]}/{m["covered"]} | {m["reference_NLL_on_covered"]:.5f} | '
                         f'{m["reference_Brier_on_covered"]:.5f} | {m["wrong_max_probability_at_least_0_7"]} | {auc} | {aurc} |')
        lines += ['', '| 相同采信比例（实际数量） | 完整错误率 | 原始算术错误率 | 匹配算术错误率 | 完整正确预测保留率 | 匹配算术正确预测保留率 |',
                  '|---|---:|---:|---:|---:|---:|']
        for coverage in (.5, .6, .8, .9):
            point = {r['method']: r for r in result['selection_at_coverage'] if r['requested_coverage'] == coverage}
            if not point:
                continue
            f, a, m = (point[name] for name in ('full', 'arithmetic', 'arithmetic_matched'))
            lines.append(f'| {f["coverage"]:.2%}（{f["retained"]}） | {f["risk"]:.2%} | {a["risk"]:.2%} | {m["risk"]:.2%} | '
                         f'{f["correct_retention"]:.2%} | {m["correct_retention"]:.2%} |')
        lines += ['', '| 方法：阈值0.7 | 采信数 | 其中正确 | 其中错误 | 已正确预测保留率 | 采信部分错误率 |',
                  '|---|---:|---:|---:|---:|---:|']
        for row in result['thresholds']:
            if row['threshold'] == .7:
                risk = '未定义' if row['selected_risk'] is None else f'{row["selected_risk"]:.2%}'
                retention = '未定义' if row['correct_retention'] is None else f'{row["correct_retention"]:.2%}'
                lines.append(f'| {NAMES[row["method"]]} | {row["selected"]} | {row["selected_correct"]} | {row["selected_wrong"]} | {retention} | {risk} |')
        lines += ['', f'逐体素 alpha、浓度和四组完整分布：`record_{i}/probabilities_and_concentration.npz`。', '']
    lines += ['## 文件', '',
              '- `final_metrics.csv`、`by_class_metrics.csv`：分类、概率评分和排序汇总。',
              '- `selection_at_coverage.csv`：预定相同采信比例下的风险和正确预测保留。',
              '- `risk_coverage.csv`、`risk_coverage.png`：全部 k 的曲线、期望计数及同分边界。',
              '- `confidence_thresholds.csv`：三个固定阈值的正确/错误保留与分母。',
              '- `summary.json`、`record_*/summary.json`、`config/`：完整协议、来源、参数和一致性检查。', '']
    return '\n'.join(lines)


def plot_curves(curves, results, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(results), figsize=(5 * len(results), 4.5), squeeze=False, layout='constrained')
    labels = {'full': 'Full + prior', 'full_evidence': 'Full evidence only',
              'arithmetic': 'Arithmetic', 'arithmetic_matched': 'Arithmetic + matched prior'}
    for i, ax in enumerate(axes[0], 1):
        for method in METHODS:
            rows = [r for r in curves if r['record'] == i and r['method'] == method]
            ax.plot([100 * r['coverage'] for r in rows], [100 * r['risk'] for r in rows], label=labels[method], linewidth=1.7)
        ax.set(xlabel='Retained coverage (%)', ylabel='Error risk among retained (%)', title=f'Record {i} | fixed local reference')
        ax.grid(alpha=.2)
    axes[0, 0].legend(fontsize=8)
    fig.suptitle('Maximum-probability ranking | expected random tie breaking | lower risk is better')
    fig.savefig(output / 'risk_coverage.png', dpi=180)
    plt.close(fig)


def compare(source_batch, output):
    source_batch, output = Path(source_batch).resolve(), Path(output).resolve()
    if output.exists() and any(output.iterdir()):
        raise ValueError('Existing results are preserved; choose a new output directory')
    original_protocol = json.loads((source_batch / 'config/protocol.json').read_text())
    if json.loads((source_batch / 'run_status.json').read_text())['status'] != 'completed':
        raise ValueError('Source comparison has not completed')
    output.mkdir(parents=True, exist_ok=True)
    config = output / 'config'
    config.mkdir()
    repo = Path(__file__).resolve().parents[2]
    snapshots = [Path(__file__), repo / 'semantic_mapping/offline/compare_classical_fusion.py',
                 repo / 'semantic_mapping/offline/fusion_mechanism_probe.py',
                 repo / 'semantic_mapping/runtime/voxel_map.py', repo / 'semantic_mapping/carla/carla_reliability.py']
    for path in snapshots:
        shutil.copy2(path, config / path.name)
    for filename, command in [('source_head.txt', ['git', 'rev-parse', 'HEAD']),
                              ('source_status.txt', ['git', 'status', '--short', '--branch'])]:
        (config / filename).write_text(subprocess.check_output(command, cwd=repo, text=True))
    write_json(config / 'protocol.json', {
        'created_at': datetime.now(ZoneInfo('Asia/Taipei')).isoformat(), 'source_batch': str(source_batch),
        'runs': original_protocol['runs'], 'methods': METHODS, 'matched_prior_formula': '(a + S_full * p_arithmetic) / (K*a + S_full)',
        'concentration_source': 'actual replayed alpha; never inferred from normalized probabilities',
        'selection_score': 'maximum output class probability for every method',
        'selection_coverage': 'retained reference voxels / common covered reference voxels',
        'coverage_targets': COVERAGES, 'retained_count_rounding': 'ceil(target * N)', 'thresholds': THRESHOLDS,
        'confidence_ties': 'exact-score groups; uniform-random within-group expected errors, with bounds',
        'AURC': 'mean_k=1..N(expected cumulative errors in top k / k); existing tie-aware metric checked',
        'correctness_AUROC': 'higher score for correct output; pairwise ties count 0.5',
        'labels': 'unchanged fixed partial geometry reference; used only for evaluation',
        'nll_floor': 1e-12, 'Brier': 'multiclass sum, not divided by class count',
        'probability_replay_tolerance': PROBABILITY_TOLERANCE,
        'fitted_parameters': False, 'independent_test_set': False})
    write_json(output / 'run_status.json', {'status': 'running'})
    results, metrics, by_class, curves, selections, thresholds = [], [], [], [], [], []
    try:
        for i, run in enumerate(original_protocol['runs'], 1):
            result, arrays = replay_concentration(run, source_batch / f'record_{i}')
            curve, selection, threshold = analyze_record(result, arrays)
            directory = output / f'record_{i}'
            directory.mkdir()
            np.savez_compressed(directory / 'probabilities_and_concentration.npz', **arrays)
            write_json(directory / 'summary.json', result)
            for method, value in result['metrics'].items():
                metrics.append({'record': i, 'input': result['input'], 'method': method,
                                **{k: v for k, v in value.items() if k != 'by_class'}})
                by_class += [{'record': i, 'method': method, 'class': name, **row} for name, row in value['by_class'].items()]
            curves += [{'record': i, **row} for row in curve]
            selections += [{'record': i, **row} for row in selection]
            thresholds += [{'record': i, **row} for row in threshold]
            results.append(result)
            print(f'Record {i} complete: all archived outputs reproduced, {int(arrays["covered"].sum())} common voxels', flush=True)
        for name, rows in [('final_metrics.csv', metrics), ('by_class_metrics.csv', by_class),
                           ('risk_coverage.csv', curves), ('selection_at_coverage.csv', selections),
                           ('confidence_thresholds.csv', thresholds)]:
            write_rows(output / name, rows)
        write_json(output / 'summary.json', {'records': results, 'recordings': len(results),
                                           'matched_independent_repeats': False})
        (output / 'README.md').write_text(report(results, source_batch))
        plot_curves(curves, results, output)
        write_json(output / 'run_status.json', {'status': 'completed', 'recordings': len(results),
                                              'all_consistency_checks_passed': True})
    except BaseException as exc:
        write_json(output / 'run_status.json', {'status': 'failed', 'error': f'{type(exc).__name__}: {exc}'})
        raise
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-batch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    compare(args.source_batch, args.output)
    print('PRIOR_SELECTION_COMPARISON_COMPLETE', args.output / 'README.md', flush=True)


if __name__ == '__main__':
    main()

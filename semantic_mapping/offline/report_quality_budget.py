"""Render completed quality-budget evaluations without modifying evidence or review state."""

import argparse
import json
from pathlib import Path

import numpy as np


NAMES = {
    'full': '完整方法', 'old_quality': '旧质量预算',
    'no_source_identity': '无源身份限制', 'unbounded_interval': '未限幅时间',
    'source_frame_average': '源帧平均', 'quality_frame_average': '质量帧平均',
}


def number(value, digits=4):
    return '未定义' if value is None else f'{value:.{digits}f}'


def markdown_report(result):
    """Every reported outcome and denominator comes from the supplied result."""
    reference = result['reference']
    methods = result['method_order']
    final = result['snapshots']['primary_end']
    classes = list(reference['candidate_counts_by_class'])
    lines = [
        '# 观测质量与证据预算分离：离线验证', '',
        f"输入：`{result['input']}`。主窗口 {result['primary_window']}，实际观察 {result['frames']} 帧。",
        f"恢复边界：{result['recovery_start']} 仿真秒；推定边界：{result['recovery_boundary_inferred']}。", '',
        '## 参考与核验状态', '',
        f"局部参考接受 {reference['valid_candidate_voxels']} 个体素，排除 {reference['excluded_voxels']} 个；类别计数：`{json.dumps(reference['candidate_counts_by_class'], ensure_ascii=False)}`。",
        f"表面容差 {reference['surface_tolerance_m']} m，竞争类别间隔 {reference['different_class_margin_m']} m；世界 ROI：{reference['roi_world_xyz']}。",
        f"评价端历史量程补偿 {reference['evaluation_only_radial_origin_compensation_m']} m；录制的预测输入始终原样回放。",
        f"图像核验记录：`{json.dumps(reference.get('rgb_review', {'status': 'not_reviewed'}), ensure_ascii=False)}`。自动绘图不代表人工核验已完成。", '',
        ('![独立几何标签投影供核验](reference_rgb_review.png)'
         if reference.get('fixed_geometry_diagnostic') else '本轮没有可用的诊断 RGB 对。'), '',
        '## 相同输入的最终结果', '',
        '| 方法 | 参考/覆盖 | ' + ' | '.join(f'{c} 正确/参考' for c in classes)
        + (' | ' if classes else '') + 'NLL | Brier | 高置信错误 |',
        '|---|---:|' + '---:|' * len(classes) + '---:|---:|---:|',
    ]
    for method in methods:
        row = final[method]
        class_cells = [f"{row['by_class'][c]['correct']}/{row['by_class'][c]['reference']}" for c in classes]
        lines.append('| ' + ' | '.join([
            NAMES.get(method, method), f"{row['reference']}/{row['covered']}", *class_cells,
            number(row['reference_NLL_on_covered']), number(row['reference_Brier_on_covered']),
            str(row['wrong_max_probability_at_least_0_7'])]) + ' |')
    lines += [
        '', '概率指标仅在有覆盖的局部参考上计算；空参考或零覆盖时为未定义。平均法与含先验方法的概率定义不同。',
        '![自然回放](natural_results.png)', '', '## 质量分数与参考一致性', '',
        '| 类别 | 观察数 | 正确输入 | AUROC | 正确均值 | 错误均值 |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for name, row in result['quality_audit'].items():
        lines.append(f"| {name} | {row['observations']} | {row['correct_inputs']} | {number(row['quality_AUROC'])} | {number(row['mean_quality_correct'])} | {number(row['mean_quality_wrong'])} |")
    lines += ['', '## 恢复分母与稳定性', '',
              '| 方法 | 全部初始错误 | 无正确恢复输入 | 新源不足 | 有效初始错误 | 最终正确/有效 | 曾稳定/有效 | 最终稳定/有效 | 最终稳定者首次稳定源数中位数 | 曾稳定者中位数 |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for method in methods:
        row = result['natural_recovery'][method]
        lines.append('| ' + ' | '.join(map(str, [
            NAMES.get(method, method), row['initially_wrong'],
            row['initially_wrong_no_correct_recovery_input'], row['initially_wrong_insufficient_sources'],
            row['eligible_initially_wrong'], row['final_correct'], row['ever_stable'], row['stable_at_end'],
            number(row['median_first_stable_source_among_final_stable'], 2),
            number(row['median_first_stable_source_among_ever_stable'], 2)])) + ' |')
    lines += ['', '有效恢复分母要求初始错误、至少六个不同更新源且出现正确输入；无正确输入与新源不足可以重叠。曾稳定和最终稳定分别统计。中位数表示对应群体首次达到稳定的源数。', '',
              '配对比较的共同有效分母及结果：', '',
              '| 比较 | 方法 | 共同有效初始错误 | 最终稳定 | 最终稳定者首次稳定源数中位数 |',
              '|---|---|---:|---:|---:|']
    for other, groups in result['common_initially_wrong_recovery'].items():
        for method, row in groups.items():
            lines.append(f"| {NAMES.get(other, other)} | {NAMES.get(method, method)} | {row['eligible_initially_wrong']} | {row['stable_at_end']} | {number(row['median_first_stable_source_among_final_stable'], 2)} |")
    lines += ['', '## 受控错误污染', '',
              f"选取 {result['controlled_case_count']} 个真实输入转换案例。每个案例按配置重复源、时间间隔与点数压力回放；这些设置共享原始记录。", '',
              '| 压力 | 级别 | 方法 | 案例数 | 初始正确分母 | 正确变错数 | 条件变错比例 |',
              '|---|---:|---|---:|---:|---:|---:|']
    for row in result['stress']:
        if row['direction'] != 'correct_to_wrong':
            continue
        if row['method'] not in ('full', 'no_source_identity', 'unbounded_interval'):
            continue
        if row['family'] == 'duplicates' and row['method'] == 'unbounded_interval':
            continue
        if row['family'] == 'gap' and row['method'] == 'no_source_identity':
            continue
        lines.append(f"| {row['family']} | {row['level']} | {NAMES.get(row['method'], row['method'])} | {row['cases']} | {row['expected_initial_state']} | {row['flip_from_correct']} | {number(row['flip_rate_given_initial_correct'])} |")
    lines += ['', '![受控压力](controlled_results.png)', '', '## 解释范围', '',
              '单条记录的局部几何参考、匹配回放和受控压力用于验证对应机制；方法总体有效性、独立重复和物理传感器验收需要另外完成。',
              '结果保留失败与未覆盖样本。阶段来源和推定标志在 validation_summary.json；全过程完成及检查状态分别在 validation_status.json、validation_checks.json。',
              '本报告从当前结果生成，不自动写入人工图像核验结论。', '']
    return '\n'.join(lines)


def plot_results(result, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    methods = result['method_order']
    final = result['snapshots']['primary_end']
    values = lambda field: [np.nan if final[m][field] is None else final[m][field] for m in methods]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5), layout='constrained')
    for axis, field, title in zip(axes,
            ('correct', 'reference_NLL_on_covered', 'wrong_max_probability_at_least_0_7'),
            ('Correct reference voxels', 'NLL on covered reference', 'High-confidence errors')):
        axis.bar(np.arange(len(methods)), values(field))
        axis.set(xticks=np.arange(len(methods)), xticklabels=methods, title=title)
        axis.tick_params(axis='x', labelrotation=60)
        axis.grid(axis='y', alpha=.2)
    fig.suptitle(f"Matched replay: {result['frames']} observations, {result['reference']['valid_candidate_voxels']} partial reference voxels")
    fig.savefig(output / 'natural_results.png', dpi=150, bbox_inches='tight')
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.5), layout='constrained')
    for axis, family, comparisons in zip(axes[:2], ('duplicates', 'gap'),
                                         (('full', 'no_source_identity'), ('full', 'unbounded_interval'))):
        for method in comparisons:
            rows = sorted([r for r in result['stress'] if r['family'] == family
                           and r['method'] == method and r['direction'] == 'correct_to_wrong'],
                          key=lambda r: r['level'])
            if rows:
                axis.plot([r['level'] for r in rows],
                          [r['flip_rate_given_initial_correct'] for r in rows], 'o-', label=method)
        axis.set(title=family, xlabel='Configured level', ylabel='Flip fraction given initially correct', ylim=(0, 1))
        if axis.lines:
            axis.legend(fontsize=8)
    for name, row in result['quality_audit'].items():
        phases = list(row['phases'])
        axes[2].plot(phases, [row['phases'][p]['mean_quality'] for p in phases], 'o-', label=name)
    axes[2].set(title='Quality by reference class', ylim=(0, 1))
    if axes[2].lines:
        axes[2].legend(fontsize=8)
    for axis in axes:
        axis.grid(alpha=.2)
    fig.suptitle(f"Controlled settings from {result['controlled_case_count']} recorded transition cases")
    fig.savefig(output / 'controlled_results.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def render_result(result, output):
    """Write derived presentation files only; the result object and evidence stay read-only."""
    output = Path(output)
    plot_results(result, output)
    (output / 'README.md').write_text(markdown_report(result))


def render_completed(directory):
    directory = Path(directory)
    status = json.loads((directory / 'validation_status.json').read_text())
    checks = json.loads((directory / 'validation_checks.json').read_text())
    if status.get('status') != 'completed' or checks.get('passed') is not True:
        raise ValueError('Only a completed validation with passing consistency checks can be rendered')
    result = json.loads((directory / 'validation_summary.json').read_text())
    render_result(result, directory)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', type=Path, required=True)
    render_completed(parser.parse_args(argv).results)


if __name__ == '__main__':
    main()

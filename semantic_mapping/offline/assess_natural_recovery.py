"""Audit correct new inputs and stable map recovery on the SAME fixed voxel keys.

Read completed comparison labels and original arrays without changing either.
By default errors are frozen at stationary clear_2. A manual exploratory capture
can freeze them at transition_to_clear, retaining corrections made while finding
the returned view. New-source and stable-update tests still use clear_2 inputs.
"""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from semantic_mapping.offline.fusion_correction_ablation import Recovery
from semantic_mapping.offline.fusion_feasibility_benchmark import method_maps
from semantic_mapping.offline.fusion_mechanism_probe import read_frame, subset, voxel_groups
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap

METHODS = ('full', 'old_quality')
MIN_CORRECT_SOURCES = 6


def prediction(voxel_map, key):
    return int(voxel_map.get_probabilities(key).argmax()) if key in voxel_map.voxels else -1


def verdict(reference_count, common_rows):
    if not reference_count:
        return 'NO_TARGET_REFERENCE', '局部参考未覆盖 chair，无法评价该目标。'
    if not common_rows:
        return 'NO_COMMON_INITIAL_ERROR', '恢复起点没有共同错误的 chair 体素，尚无配对恢复样本。'
    if not any(r['both_have_correct_input'] for r in common_rows):
        return 'NO_CORRECT_REOBSERVATION', '同一批共同错误 chair 体素尚未获得正确新输入，不能据此判断融合纠错能力。'
    if not any(r['both_have_six_correct_sources'] for r in common_rows):
        return 'CORRECT_INPUT_INSUFFICIENT', '已出现正确新输入，但没有共同错误 chair 体素在两方法中都获得六个正确有效新源。'
    return 'RECOVERY_EVALUABLE', '存在具备六个正确有效新源的配对 chair 个案，可比较实际恢复结果；不代表总体有效或显著。'


def summarize(rows):
    wrong = [r for r in rows if r['initial_wrong']]
    supported = [r for r in wrong if r['correct_sources'] >= MIN_CORRECT_SOURCES]
    stable = [r for r in wrong if r['stable_at_end']]
    return {
        'reference': len(rows),
        'initial_covered': sum(r['initial_covered'] for r in rows),
        'initial_uncovered': sum(not r['initial_covered'] for r in rows),
        'initial_wrong': len(wrong),
        'newly_wrong_since_reference': sum(r['initially_correct_before_perturbation'] for r in wrong),
        'reobserved': sum(r['distinct_sources'] > 0 for r in wrong),
        'with_correct_input': sum(r['correct_sources'] > 0 for r in wrong),
        'with_six_correct_sources': len(supported),
        'with_six_consecutive_correct_inputs': sum(r['max_correct_input_streak'] >= 6 for r in wrong),
        'without_correct_input': sum(r['correct_sources'] == 0 for r in wrong),
        'final_correct_all_initial_errors': sum(r['final_correct'] for r in wrong),
        'correct_on_stationary_arrival': sum(r.get('correct_on_stationary_arrival', False) for r in wrong),
        'ever_stable_all_initial_errors': sum(r['first_stable_sec'] is not None for r in wrong),
        'stable_at_end_all_initial_errors': len(stable),
        'not_stable_at_end_all_initial_errors': len(wrong) - len(stable),
        'ever_reverted': sum(r['ever_reverted'] for r in wrong),
        'with_six_correct_sources_stable_at_end': sum(r['stable_at_end'] for r in supported),
        'first_stable_seconds_among_final_stable': [r['first_stable_sec'] for r in stable],
    }


def paired_rows(rows, class_name):
    by_method = {m: {(r['voxel_x'], r['voxel_y'], r['voxel_z']): r for r in rows
                     if r['method'] == m and r['class'] == class_name and r['initial_wrong']}
                 for m in METHODS}
    common = sorted(set(by_method['full']) & set(by_method['old_quality']))
    result = []
    for key in common:
        a, b = (by_method[m][key] for m in METHODS)
        result.append({
            'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2], 'class': class_name,
            'both_have_correct_input': a['correct_sources'] > 0 and b['correct_sources'] > 0,
            'both_have_six_correct_sources': min(a['correct_sources'], b['correct_sources']) >= MIN_CORRECT_SOURCES,
            'full_correct_sources': a['correct_sources'], 'old_quality_correct_sources': b['correct_sources'],
            'full_first_stable_sec': a['first_stable_sec'], 'old_quality_first_stable_sec': b['first_stable_sec'],
            'full_stable_at_end': a['stable_at_end'], 'old_quality_stable_at_end': b['stable_at_end'],
            'full_final_correct': a['final_correct'], 'old_quality_final_correct': b['final_correct'],
        })
    return result


def make_report(result):
    lines = ['# 自然恢复输入与结果诊断', '',
             f'结论代码：**{result["verdict"]}**', '', result['interpretation'], '',
             f'输入：`{result["input"]}`。错误集合固定于 {result["cohort_start_sim_sec"]:.3f} 仿真秒（{result["cohort_origin"]}）；'
             f'静止恢复观察从 {result["recovery_start_sim_sec"]:.3f} 仿真秒开始。', '',
             '## 首先核验同一批错误 chair 体素', '',
             '| 方法 | 初始错误 | 被新源重见 | 有正确输入 | 至少6个正确新源 | 最终正确/全部初错 | 最终稳定/全部初错 |',
             '|---|---:|---:|---:|---:|---:|---:|']
    for m in METHODS:
        v = result['by_class'].get('chair', {}).get(m, summarize([]))
        n = v['initial_wrong']
        lines.append(f"| {m} | {n} | {v['reobserved']} | {v['with_correct_input']} | "
                     f"{v['with_six_correct_sources']} | {v['final_correct_all_initial_errors']}/{n} | "
                     f"{v['stable_at_end_all_initial_errors']}/{n} |")
    pair = result['paired_chair']
    lines += ['', f"共同初始错误：{pair['common_initial_wrong']}；两方法均有正确输入：{pair['both_have_correct_input']}；"
              f"两方法均有至少六个正确新源：{pair['both_have_six_correct_sources']}。", '',
              '| 配对集合 | 分母 | 完整方法最终稳定 | 旧预算最终稳定 |', '|---|---:|---:|---:|']
    for title, name in [('全部共同初始错误', 'all_common'), ('两方法均有六个正确新源', 'supported_common')]:
        value = pair[name]
        lines.append(f"| {title} | {value['count']} | {value['full_stable_at_end']} | {value['old_quality_stable_at_end']} |")
    lines += ['', '首次稳定秒数从静止恢复开始计，只对明确标记的恢复者列出，未恢复者保留在分母。', '',
              '## 到达静止恢复视角时已正确的初始错误', '',
              '| 方法 | 全部类别 | chair |', '|---|---:|---:|']
    for m in METHODS:
        total = sum(v[m]['correct_on_stationary_arrival'] for v in result['by_class'].values())
        chair = result['by_class'].get('chair', {}).get(m, {}).get('correct_on_stationary_arrival', 0)
        lines.append(f'| {m} | {total} | {chair} |')
    lines += ['', '此项保留寻找恢复视角期间已纠正的体素；它不等于已满足六个静止新源的稳定性要求。', '',
              '## 所有参考类别的失败边界', '',
              '| 类别 | 方法 | 参考数 | 初始错误 | 无正确输入 | 有6个正确新源 | 最终稳定/全部初错 |',
              '|---|---|---:|---:|---:|---:|---:|']
    for cls, methods in result['by_class'].items():
        for m, value in methods.items():
            lines.append(f"| {cls} | {m} | {value['reference']} | {value['initial_wrong']} | "
                         f"{value['without_correct_input']} | {value['with_six_correct_sources']} | "
                         f"{value['stable_at_end_all_initial_errors']}/{value['initial_wrong']} |")
    lines += ['', '## 解释与范围', '',
              '- 稳定恢复：六个不同、正有效贡献的新源更新后地图类别连续正确；同时报告结束时是否仍稳定。',
              '- 正确输入来自记录点的质量加权类别分布，与固定独立局部参考比较；不改模型输出或错误标签。',
              '- 正确支持门槛预设为六个正确有效不同源；它表示可以分析个案，不保证纠错、样本量充足或统计显著。',
              '- 同一体素通过原参考 NPZ 中的固定三维 key 匹配，不用附近另一把椅子或全图正确率替代。',
              '- 错误集合在报告所示阶段开始时固定。手动模式固定于不利段结束，保留到位时已纠正者；旧自动模式固定于 clear_2。',
              '- 只计采集时间与图像源时间均不早于 clear_2 的输入；更早采集而延迟处理的帧单独排除。',
              '- 未覆盖、未重新观察、错误新输入、未恢复和恢复后回错均保留。table 等类别不因表现差而删除。',
              '- 标签仍为局部几何候选；代表 RGB、几何关联和移动扫描需要核验。一个新视角并不自动成为正确视角。',
              '- 单条记录属于恢复输入可行性实验，不代表独立重复或泛化；计算完成不表示恢复通过。', '',
              '逐体素结果：`recovery_voxels.csv`；配对个案：`paired_chair.csv`；完整机器结果：`summary.json`。', '']
    return '\n'.join(lines)


def assess(run, output, cohort_origin='clear_2'):
    run, output = Path(run).resolve(), Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError('Choose a new or empty recovery output directory')
    status = json.loads((run / 'comparison/validation_status.json').read_text())
    checks = json.loads((run / 'comparison/validation_checks.json').read_text())
    if status.get('status') != 'completed' or checks.get('passed') is not True:
        raise ValueError('Recovery assessment requires a completed, consistent comparison')
    params = json.loads((run / 'fusion_trace/parameters.json').read_text())
    profile = open_profile(params['ontology_profile'])
    phases = {p['phase']: float(p['sim_sec']) for p in json.loads((run / 'config/phases_recorded.json').read_text())}
    if cohort_origin not in ('clear_2', 'transition_to_clear'):
        raise ValueError('Cohort origin must be clear_2 or transition_to_clear')
    start, recovery, end = phases['clear_1'], phases['clear_2'], phases['end']
    cohort_start = phases[cohort_origin]
    with np.load(run / 'comparison/reference_labels.npz', allow_pickle=False) as a:
        labels = {tuple(map(int, k)): int(c) for k, c, valid in
                  zip(a['voxel_keys'], a['class_ids'], a['valid_mask']) if valid}
    maps = {m: vm for m, vm in method_maps(params).items() if m in METHODS}
    trackers = {m: {key: Recovery(label) for key, label in labels.items()} for m in METHODS}
    baseline = initial = stationary_arrival = None
    delayed = 0
    events = [json.loads(line) for line in (run / 'fusion_trace/events.jsonl').read_text().splitlines()]
    for e in events:
        stamp = e['processed_sim_sec']
        if not start <= stamp < end:
            continue
        if baseline is None and stamp >= phases['transition_to_oblique']:
            baseline = {m: {key: prediction(vm, key) for key in labels} for m, vm in maps.items()}
        if initial is None and stamp >= cohort_start:
            initial = {m: {key: prediction(vm, key) for key in labels} for m, vm in maps.items()}
        if stationary_arrival is None and stamp >= recovery:
            stationary_arrival = {m: {key: prediction(vm, key) for key in labels} for m, vm in maps.items()}
        if e['event'] == 'prune':
            for vm in maps.values():
                vm.prune(e['now_sec'], dynamic_class_ids=profile.dynamic_ids,
                         dynamic_ttl_sec=params['dynamic_voxel_ttl_sec'], stale_ttl_sec=params['voxel_ttl_sec'],
                         center=e['center'], max_distance_m=params['voxel_prune_radius_m'], max_count=params['voxel_max_count'])
            if initial is not None:
                for m, vm in maps.items():
                    for key, tracker in trackers[m].items():
                        tracker.set_prediction(prediction(vm, key))
            continue
        frame = read_frame(run / 'fusion_trace', e, profile.K)
        source = tuple(e['source_id'])
        for vm in maps.values():
            vm.update(**frame, timestamp_sec=e['observation_ns']/1e9, source_id=source)
        if stationary_arrival is None:
            continue
        # Actual map changes from delayed inputs still break a stability streak.
        for m, vm in maps.items():
            for key, tracker in trackers[m].items():
                tracker.set_prediction(prediction(vm, key))
        if e['observation_ns']/1e9 < recovery or source[1]/1e9 < recovery:
            delayed += 1
            continue
        for key, ids in voxel_groups(frame, params['voxel_size']).items():
            if key not in labels:
                continue
            local = subset(frame, ids)
            weights = np.clip(local['reliability'], 0., 1.)
            if weights.sum() <= 1e-9:
                continue
            probability = (VoxelMap.softmax(local['logits']) * weights[:, None]).sum(axis=0) / weights.sum()
            for m, vm in maps.items():
                contribution = vm.last_effective_updates.get(key, (0., None))[0]
                if contribution > 0:
                    trackers[m][key].observe(source, probability, prediction(vm, key), stamp)
    if baseline is None or initial is None or stationary_arrival is None:
        raise ValueError('No observation events cross the baseline/recovery boundaries')
    rows = []
    for m, vm in maps.items():
        for key, label in sorted(labels.items()):
            tracker = trackers[m][key]
            tracker.set_prediction(prediction(vm, key))
            rows.append({
                'method': m, 'voxel_x': key[0], 'voxel_y': key[1], 'voxel_z': key[2],
                'class': profile.classes[label], 'initial_covered': initial[m][key] >= 0,
                'initial_wrong': initial[m][key] >= 0 and initial[m][key] != label,
                'correct_on_stationary_arrival': stationary_arrival[m][key] == label,
                'initially_correct_before_perturbation': baseline[m][key] == label,
                'distinct_sources': len(tracker.seen), 'correct_sources': tracker.correct_inputs,
                'max_correct_input_streak': tracker.max_input_streak,
                'final_correct': prediction(vm, key) == label,
                'stable_at_end': tracker.stable_at_end,
                'first_stable_sec': None if tracker.stable_sec is None else float(tracker.stable_sec-recovery),
                'first_stable_source': tracker.first_stable, 'ever_reverted': tracker.reverted,
            })
    class_counts = Counter(profile.classes[label] for label in labels.values())
    pairs = paired_rows(rows, 'chair')
    code, interpretation = verdict(class_counts['chair'], pairs)
    def group_summary(group):
        return {'count': len(group), **{m + '_stable_at_end': sum(r[m + '_stable_at_end'] for r in group) for m in METHODS},
                **{m + '_first_stable_seconds_among_final_stable': [r[m + '_first_stable_sec'] for r in group
                      if r[m + '_stable_at_end']] for m in METHODS}}
    result = {
        'input': str(run), 'verdict': code, 'interpretation': interpretation,
        'cohort_origin': cohort_origin, 'cohort_start_sim_sec': cohort_start,
        'recovery_start_sim_sec': recovery, 'recovery_end_sim_sec': end,
        'minimum_correct_sources': MIN_CORRECT_SOURCES, 'target_class': 'chair',
        'delayed_pre_recovery_frames_not_counted_as_new': delayed,
        'reference_count_by_class': dict(class_counts),
        'by_class': {cls: {m: summarize([r for r in rows if r['class'] == cls and r['method'] == m])
                           for m in METHODS} for cls in class_counts},
        'paired_chair': {
            'common_initial_wrong': len(pairs),
            'both_have_correct_input': sum(r['both_have_correct_input'] for r in pairs),
            'both_have_six_correct_sources': sum(r['both_have_six_correct_sources'] for r in pairs),
            'all_common': group_summary(pairs),
            'supported_common': group_summary([r for r in pairs if r['both_have_six_correct_sources']]),
        },
        'scope': 'Same-key partial-reference audit; exploratory input feasibility, not overall efficacy',
    }
    output.mkdir(parents=True, exist_ok=True)
    for name, values in [('recovery_voxels.csv', rows), ('paired_chair.csv', pairs)]:
        with (output / name).open('w', newline='') as stream:
            if values:
                writer = csv.DictWriter(stream, fieldnames=list(values[0]))
                writer.writeheader()
                writer.writerows(values)
    (output / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    (output / 'README.md').write_text(make_report(result))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--cohort-origin', choices=['clear_2', 'transition_to_clear'], default='clear_2')
    args = parser.parse_args()
    result = assess(args.run, args.output, args.cohort_origin)
    print(result['verdict'], result['interpretation'])
    print('报告：', args.output / 'README.md')


if __name__ == '__main__':
    main()

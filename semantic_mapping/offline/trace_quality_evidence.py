"""Trace cached source/voxel evidence without model inference or map reconstruction.

The diagnostic phase reproduces saved alpha from grouped cached measurements.
An experiment, if justified by that phase, is a separate explicit invocation.
"""

import argparse
import csv
import json
from pathlib import Path
import shutil
import time

import numpy as np

from semantic_mapping.offline.compare_budget_confirmation import voxel_reference
from semantic_mapping.offline.compare_classical_fusion import write_json
from semantic_mapping.offline.compare_scannetpp_fusion import EVAL_CLASSES, segmentation_metrics, UNOBSERVED
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.refine_scannetpp_fusion import probability_metrics
from semantic_mapping.runtime.voxel_map import VoxelMap


def collect(source, protocol, keys):
    """Use the exact runtime grouping, posterior and float32 alpha injections."""
    parameters = protocol['parameters']
    lookup = {tuple(k): i for i, k in enumerate(keys)}
    alpha = np.full((len(keys), 8), parameters['evidence_prior'], dtype=np.float32)
    rows = []
    source_seen = set()
    last_time = None
    for number, fid in enumerate(protocol['selected_frame_ids']):
        with np.load(source/'observations'/f'frame_{fid:06d}.npz') as z:
            points, logits, quality = (z[k] for k in ('points', 'logits', 'reliability'))
            stamp, ns = float(z['timestamp_sec']), int(z['source_ns'])
        # This cache has distinct chronologically separated sources. No source
        # gate, temporal attenuation, decay, pruning or auxiliary state is active.
        assert ns not in source_seen
        assert last_time is None or ns-last_time >= parameters['evidence_decay_reference_sec']*1e9
        source_seen.add(ns)
        last_time = ns
        groups, inverse = np.unique(np.floor(points/parameters['voxel_size']).astype(int),
                                    axis=0, return_inverse=True)
        ids = np.array([lookup[tuple(k)] for k in groups])
        count = np.bincount(inverse)
        q = np.clip(quality, 0., 1.).astype(float)
        p = VoxelMap.softmax(logits)
        qsum = np.bincount(inverse, weights=q)
        raw = np.column_stack([np.bincount(inverse, weights=p[:, c]) for c in range(8)]) / count[:, None]
        weighted = np.column_stack([np.bincount(inverse, weights=q*p[:, c]) for c in range(8)]) / qsum[:, None]
        budget = np.minimum(count, parameters['max_frame_evidence']) * qsum/count
        assert np.all(budget > 0)
        alpha[ids] += (parameters['evidence_strength']*budget[:, None]*weighted).astype(np.float32)
        cap = alpha[ids].sum(1) > parameters['max_total_evidence']
        # A triggered cap would require reconstructing the runtime rescaling.
        # This original cache is known not to reach it; fail rather than omit it.
        assert not cap.any()
        rows.append(dict(ids=ids, raw=raw, probability=weighted, quality=qsum/count,
                         count=count, budget=budget, alpha=alpha[ids].copy(),
                         frame=np.full(len(ids), fid), number=np.full(len(ids), number),
                         source_ns=np.full(len(ids), ns), timestamp=np.full(len(ids), stamp)))
    events = {k: np.concatenate([r[k] for r in rows]) for k in rows[0]}
    return events, alpha


def diagnose(source, output):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=False)
    config = output/'config'
    config.mkdir()
    protocol = json.loads((source/'config/protocol.json').read_text())
    write_json(config/'diagnostic_intent.json', {
        'source': str(source), 'frames': protocol['selected_frame_ids'],
        'initial': 'first positive source/voxel update; always-correct requires >=2 sources',
        'diagnosis': 'all covered pure-reference voxels; mixed voxels retained for full mesh metrics',
        'candidate': 'not selected until diagnostic statistics have been inspected',
        'scope': 'cached observation arithmetic only; no model, map reconstruction, ROS or smoothing',
    })
    shutil.copy2(source/'config/protocol.json', config/'source_protocol.json')
    with np.load(source/'voxel_probabilities.npz') as z:
        keys, original, original_mean = z['voxel_keys'], z['alpha'], z['arithmetic']
    e, alpha = collect(source, protocol, keys)
    np.testing.assert_allclose(alpha, original, rtol=0., atol=1e-5)
    probability = alpha.astype(float)/alpha.astype(float).sum(1, keepdims=True)
    np.testing.assert_allclose(probability, original/original.sum(1, keepdims=True), rtol=0., atol=5e-7)
    size = len(keys)
    counts = np.bincount(e['ids'], minlength=size)
    sums = np.zeros((size, 8))
    raw_sums = np.zeros_like(sums)
    np.add.at(sums, e['ids'], e['probability'])
    np.add.at(raw_sums, e['ids'], e['raw'])
    mean = sums/counts[:, None]
    np.testing.assert_allclose(mean, original_mean, rtol=0., atol=5e-7)
    np.savez_compressed(output/'events.npz', **e)
    np.savez_compressed(output/'baseline.npz', voxel_keys=keys, alpha=alpha,
                        full=probability, arithmetic=mean)
    # Labels are used only for diagnosis and representative-case selection.
    with np.load(source/'predictions.npz') as z:
        xyz, bits, canonical = z['xyz'], z['label_bits'], z['canonical']
    lookup, truth = voxel_reference(xyz, bits, canonical, keys, protocol['parameters']['voxel_size'])
    valid = truth >= 0
    first = np.full(size, -1)
    ever_wrong = np.zeros(size, bool)
    ever_correct = np.zeros(size, bool)
    correct_sources = np.zeros(size, int)
    raw_correct_sources = np.zeros(size, int)
    later_correct = np.zeros(size, int)
    good_budget = np.zeros(size)
    bad_budget = np.zeros(size)
    good_count = np.zeros(size, int)
    bad_count = np.zeros(size, int)
    first_correct_event = np.full(size, -1)
    for j, i in enumerate(e['ids']):
        pred = int(e['alpha'][j].argmax())
        initial = first[i] < 0
        if initial:
            first[i] = pred
        ever_wrong[i] |= pred != truth[i]
        ever_correct[i] |= pred == truth[i]
        good = int(e['probability'][j].argmax()) == truth[i]
        correct_sources[i] += good
        raw_correct_sources[i] += int(e['raw'][j].argmax()) == truth[i]
        later_correct[i] += good and not initial
        if good:
            good_budget[i] += e['budget'][j]
            good_count[i] += 1
            if first_correct_event[i] < 0:
                first_correct_event[i] = j
        else:
            bad_budget[i] += e['budget'][j]
            bad_count[i] += 1
    final = probability.argmax(1)
    average = mean.argmax(1)
    initially_wrong = valid & (first != truth)
    failed = initially_wrong & (later_correct > 0) & (final != truth)
    corrected = initially_wrong & (later_correct > 0) & (final == truth)
    always = valid & ~ever_wrong & (counts >= 2)
    wrong = valid & (final != truth)
    boundary = np.zeros(size, bool)
    key_index = {tuple(k): i for i, k in enumerate(keys)}
    for i in np.flatnonzero(valid):
        for axis in range(3):
            for offset in (-1, 1):
                k = keys[i].copy(); k[axis] += offset
                neighbor = key_index.get(tuple(k))
                if neighbor is not None and truth[neighbor] >= 0 and truth[neighbor] != truth[i]:
                    boundary[i] = True
    cohorts = {'failed_recovery': failed, 'successful_recovery': corrected, 'always_correct': always}
    cohort_rows = []
    for name, mask in cohorts.items():
        for c in range(8):
            m = mask & (truth == c)
            cohort_rows.append({'cohort': name, 'class': EVAL_CLASSES[c], 'voxels': int(m.sum()),
                                'boundary_voxels': int((m & boundary).sum())})
    write_rows(output/'cohorts.csv', cohort_rows)
    C_tail = np.zeros(size, bool)
    for i in np.flatnonzero(failed):
        js = np.flatnonzero(e['ids'] == i)
        tail = js[len(js)//2:]
        C_tail[i] = e['probability'][tail].mean(0).argmax() == truth[i] and average[i] != truth[i]
    B_harmed = valid & (average == truth) & (final != truth)
    B_helped = valid & (average != truth) & (final == truth)
    evidence = {
        'map_voxels': size, 'pure_reference_voxels': int(valid.sum()),
        'mixed_or_unreferenced_voxels': int((~valid).sum()),
        'pure_final_wrong': int(wrong.sum()), 'initially_wrong': int(initially_wrong.sum()),
        'failed_recovery_with_later_correct_sources': int(failed.sum()),
        'failed_recovery_temporarily_correct_then_wrong': int((failed & ever_correct).sum()),
        'failed_recovery_never_map_correct': int((failed & ~ever_correct).sum()),
        'successful_recovery': int(corrected.sum()), 'always_correct_at_least_two_sources': int(always.sum()),
        'A_wrong_no_correct_weighted_frame': int((wrong & (correct_sources == 0)).sum()),
        'A_wrong_no_correct_raw_or_weighted_frame': int((wrong & (correct_sources == 0) & (raw_correct_sources == 0)).sum()),
        'B_equal_frame_correct_full_wrong': int(B_harmed.sum()),
        'B_full_correct_equal_frame_wrong': int(B_helped.sum()),
        'C_failed_recovery_correct_tail_mean_but_wrong_total_equal_mean': int(C_tail.sum()),
        'cap_hits': 0, 'max_total_concentration': float(alpha.sum(1).max()),
        'same_source_rejections': 0, 'temporal_attenuated_updates': 0,
        'frame_support_capped_updates': int((e['count'] > protocol['parameters']['max_frame_evidence']).sum()),
        'source_voxel_events': len(e['ids']),
        'within_frame_raw_correct_weighted_wrong_events': int(((e['raw'].argmax(1) == truth[e['ids']]) & (e['probability'].argmax(1) != truth[e['ids']]) & valid[e['ids']]).sum()),
        'pure_boundary_voxels': int((valid & boundary).sum()),
        'pure_boundary_wrong': int((wrong & boundary).sum()),
        'pure_interior_wrong': int((wrong & ~boundary).sum()),
        'per_class': {},
    }
    for c, name in enumerate(EVAL_CLASSES):
        m = valid & (truth == c)
        g = (e['probability'].argmax(1) == c) & m[e['ids']]
        b = (e['probability'].argmax(1) != c) & m[e['ids']]
        evidence['per_class'][name] = {
            'pure_voxels': int(m.sum()), 'wrong': int((m & wrong).sum()),
            'no_correct_source': int((m & wrong & (correct_sources == 0)).sum()),
            'weighting_harmed': int((m & B_harmed).sum()), 'weighting_helped': int((m & B_helped).sum()),
            'correct_event_count': int(g.sum()), 'wrong_event_count': int(b.sum()),
            'correct_mean_quality': float(e['quality'][g].mean()) if g.any() else None,
            'wrong_mean_quality': float(e['quality'][b].mean()) if b.any() else None,
            'correct_mean_budget': float(e['budget'][g].mean()) if g.any() else None,
            'wrong_mean_budget': float(e['budget'][b].mean()) if b.any() else None,
        }
    write_json(output/'diagnosis.json', evidence)
    np.savez_compressed(output/'voxel_diagnosis.npz', truth=truth, lookup=lookup, boundary=boundary,
                        first=first, final=final, counts=counts, later_correct=later_correct,
                        **cohorts, weighting_harmed=B_harmed, weighting_helped=B_helped)
    representatives = []
    for name, mask in cohorts.items():
        chosen = []
        for preferred in (4, 5):
            pool = np.flatnonzero(mask & (truth == preferred))
            if len(pool):
                # Prefer a class-boundary example, then longest evidence history.
                order = np.lexsort((-counts[pool], -boundary[pool].astype(int)))
                chosen.append(int(pool[order[0]]))
        if not chosen:
            pool = np.flatnonzero(mask & boundary)
            if not len(pool):
                pool = np.flatnonzero(mask)
            if len(pool):
                chosen = [int(pool[np.argmax(counts[pool])])]
        for i in chosen:
            rows = []
            for j in np.flatnonzero(e['ids'] == i):
                v = int(final[i]); y = int(truth[i])
                delta = e['budget'][j]*e['probability'][j]
                row = {'frame_id': int(e['frame'][j]), 'source_ns': int(e['source_ns'][j]),
                       'timestamp_sec': float(e['timestamp'][j]), 'point_count': int(e['count'][j]),
                       'raw_mean_probability': e['raw'][j].tolist(), 'quality_weighted_probability': e['probability'][j].tolist(),
                       'mean_quality': float(e['quality'][j]), 'point_support': float(min(e['count'][j], protocol['parameters']['max_frame_evidence'])),
                       'actual_budget': float(e['budget'][j]), 'contribution': delta.tolist(),
                       'cumulative_evidence': (e['alpha'][j]-protocol['parameters']['evidence_prior']).tolist(),
                       'map_prediction': EVAL_CLASSES[int(e['alpha'][j].argmax())],
                       'correct_class_evidence': float(e['alpha'][j,y]-protocol['parameters']['evidence_prior']),
                       'final_class_evidence': float(e['alpha'][j,v]-protocol['parameters']['evidence_prior']),
                       'alpha_sum': float(e['alpha'][j].sum()), 'cap_triggered': False,
                       'source_rejected': False, 'interval_scale': 1.}
                rows.append(row)
            representatives.append({'cohort': name, 'index': i, 'key': keys[i].tolist(),
                                    'truth': EVAL_CLASSES[int(truth[i])], 'final': EVAL_CLASSES[int(final[i])],
                                    'boundary': bool(boundary[i]), 'events': rows})
    write_json(output/'representatives.json', representatives)
    # Raw per-point evidence for every representative: no averaging hides an input.
    with (output/'representative_points.csv').open('w') as handle:
        writer = csv.writer(handle)
        writer.writerow(['voxel_index','frame_id','point_index','x','y','z','quality', *['p_'+c for c in EVAL_CLASSES]])
        selected = {x['index'] for x in representatives}
        for fid in protocol['selected_frame_ids']:
            with np.load(source/'observations'/f'frame_{fid:06d}.npz') as z:
                groups = np.floor(z['points']/protocol['parameters']['voxel_size']).astype(int)
                p = VoxelMap.softmax(z['logits'])
                for j, k in enumerate(groups):
                    i = key_index[tuple(k)]
                    if i in selected:
                        writer.writerow([i,fid,j,*z['points'][j],z['reliability'][j],*p[j]])
    evidence['diagnostic_seconds'] = time.monotonic()-started
    write_json(output/'diagnosis.json', evidence)
    print(json.dumps(evidence, ensure_ascii=False, indent=2), flush=True)


def best_truth_margin(probability, truth):
    """GT-dependent diagnostic upper bound, never a prediction policy.

    Maximize the minimum true-vs-other class margin over the convex hull of
    observed posteriors. No individual argmax need be correct for this to work.
    """
    from scipy.optimize import linprog

    probability = np.asarray(probability, dtype=float)
    count, classes = probability.shape
    competitors = np.arange(classes) != truth
    margin = probability[:, truth, None]-probability[:, competitors]
    result = linprog(np.r_[np.zeros(count), -1.],
                     A_ub=np.c_[-margin.T, np.ones(classes-1)], b_ub=np.zeros(classes-1),
                     A_eq=np.r_[np.ones(count), 0.][None, :], b_eq=[1.],
                     bounds=[(0., None)]*count+[(None, None)], method='highs')
    if not result.success:
        raise RuntimeError(result.message)
    return float(result.x[-1])


def finish_report(source, output):
    """Finish reporting saved diagnostics; no new mechanism is evaluated."""
    protocol = json.loads((output/'config/source_protocol.json').read_text())
    parameters = protocol['parameters']
    diagnosis = json.loads((output/'diagnosis.json').read_text())
    with np.load(output/'events.npz') as z:
        events = {k: z[k] for k in z.files}
    with np.load(output/'voxel_diagnosis.npz') as z:
        state = {k: z[k] for k in z.files}
    with np.load(output/'baseline.npz') as z:
        keys, alpha, mean = z['voxel_keys'], z['alpha'].astype(float), z['arithmetic']
    feasibility_path = output/'input_feasibility.json'
    if not feasibility_path.exists():
        started = time.monotonic()
        rows = []
        truth = state['truth']
        for i in np.flatnonzero((truth >= 0) & (state['final'] != truth)):
            p = events['probability'][events['ids'] == i]
            direct = np.any(p.argmax(1) == truth[i])
            margin = None if direct else best_truth_margin(p, int(truth[i]))
            rows.append({'index': int(i), 'class': int(truth[i]),
                         'possible_with_nonnegative_temporal_reweighting': bool(direct or margin > 1e-8),
                         'max_min_margin': margin})
        summary = {'diagnostic_only': 'GT-dependent convex-hull upper bound; not a prediction or candidate policy',
                   'wrong_voxels': len(rows),
                   'impossible': sum(not x['possible_with_nonnegative_temporal_reweighting'] for x in rows),
                   'per_class': {}, 'seconds': time.monotonic()-started}
        for c in range(8):
            group = [x for x in rows if x['class'] == c]
            summary['per_class'][c] = {'wrong': len(group), 'impossible': sum(
                not x['possible_with_nonnegative_temporal_reweighting'] for x in group)}
        write_json(feasibility_path, {'summary': summary, 'voxels': rows})
    feasibility = json.loads(feasibility_path.read_text())['summary']
    # The user explicitly requires no forced fusion change if A dominates.
    write_json(output/'config/experiment_decision.json', {
        'decision': 'No candidate: follow user A branch; do not force a fusion modification',
        'reason': f"{feasibility['impossible']}/{feasibility['wrong_voxels']} pure wrong voxels "
                  'cannot be corrected by any nonnegative temporal reweighting of the supplied posteriors. '
                  f"Full weighting helps {diagnosis['B_full_correct_equal_frame_wrong']} and harms "
                  f"{diagnosis['B_equal_frame_correct_full_wrong']} relative to equal-frame pooling. "
                  'No total cap/source/time suppression observed.',
        'candidate_runs': 0, 'trained_models': 0, 'runtime_algorithm_diff': 0,
        'remaining_ambiguity': 'Input semantics conditional on current association; RGB-depth '
                               'projection/occlusion and upstream model errors are not separable here.',
    })
    mass = (alpha-parameters['evidence_prior']).sum(1, keepdims=True)
    full = alpha/alpha.sum(1, keepdims=True)
    matched = (parameters['evidence_prior']+mass*mean)/(8*parameters['evidence_prior']+mass)
    np.testing.assert_array_equal(matched.argmax(1), mean.argmax(1))
    with np.load(source/'predictions.npz') as z:
        xyz, bits, canonical = z['xyz'], z['label_bits'], z['canonical']
    lookup, truth = state['lookup'], state['truth']
    covered = lookup >= 0
    probabilities = {'full': full, 'matched_mean': matched}
    results, class_rows, predictions = {}, [], {}
    first_correct = (truth >= 0) & (state['first'] == truth)
    initially_wrong = (truth >= 0) & ~first_correct
    for name, p in probabilities.items():
        pred = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
        pred[covered] = p.argmax(1)[lookup[covered]]
        result = segmentation_metrics(pred, bits, canonical)
        result.update(probability_metrics(p, lookup, bits, canonical))
        correct = p.argmax(1) == truth
        result.update({'pure_voxels': int((truth >= 0).sum()),
                       'initially_wrong': int(initially_wrong.sum()),
                       'initially_wrong_final_correct': int((initially_wrong & correct).sum()),
                       'initially_correct': int(first_correct.sum()),
                       'initially_correct_final_wrong': int((first_correct & ~correct).sum()),
                       'failed_recovery_cohort_corrected': int((state['failed_recovery'] & correct).sum()),
                       'successful_recovery_cohort_lost': int((state['successful_recovery'] & ~correct).sum()),
                       'always_correct_cohort_lost': int((state['always_correct'] & ~correct).sum()),
                       'baseline_wrong_to_correct': int(((truth >= 0) & (state['final'] != truth) & correct).sum()),
                       'baseline_correct_to_wrong': int(((truth >= 0) & (state['final'] == truth) & ~correct).sum())})
        results[name] = result
        predictions[name] = pred
        class_rows.extend({'method': name, 'class': c, 'IoU': result['per_class_IoU'][i]}
                          for i, c in enumerate(EVAL_CLASSES))
    np.savez_compressed(output/'comparison.npz', voxel_keys=keys, full=full, matched_mean=matched,
                        **{'prediction_'+k: v for k, v in predictions.items()})
    write_json(output/'results.json', {'methods': results, 'candidate': None, 'decision': 'A: no forced modification'})
    write_rows(output/'metrics.csv', [{'method': name, **{k: v for k, v in r.items()
               if k not in ('per_class_IoU', 'confusion')}} for name, r in results.items()])
    write_rows(output/'by_class.csv', class_rows)
    cases = json.loads((output/'representatives.json').read_text())
    trace = ['# 三类代表体素的完整演化', '',
             '选择规则：每组优先table、shelf；同类优先有异类六邻格的边界体素，再取观测源最多者。'
             '这是诊断选例，不是随机样本。没有始终正确且至少两源的纯shelf体素，不补造该案例。', '',
             '全概率、全部八类贡献/累计量见[JSON](representatives.json)；'
             '每个代表体素的全部原始点概率、质量和坐标见[逐点CSV](representative_points.csv)。', '',
             '表中p是帧内质量加权后验，q是点质量均值，n是点数，b=min(n,3)q；'
             'E不含对称先验。原始未加权帧概率与p分开保存。所有行时间支持=1、源接纳成功、总量上限未触发。', '']
    for case in cases:
        y = EVAL_CLASSES.index(case['truth'])
        z = int(np.argmax(np.where(np.arange(8) == y, -np.inf, alpha[case['index']])))
        trace += [f"## {case['cohort']}：{case['key']}，真值{case['truth']}，最终{case['final']}", '',
                  f"边界={case['boundary']}。固定错误对手z={EVAL_CLASSES[z]}；最后一列为每一步所有错误类中最大累计证据。", '',
                  '| frame | 原始均值top1 | p真值 | p对手 | n | q | b | ΔE真值 | ΔE对手 | E真值 | E对手 | 最大错误类:E | 地图类别 |',
                  '|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|']
        for event in case['events']:
            cumulative = np.array(event['cumulative_evidence'])
            w = int(np.argmax(np.where(np.arange(8) == y, -np.inf, cumulative)))
            event['strongest_wrong_class'] = EVAL_CLASSES[w]
            event['strongest_wrong_evidence'] = float(cumulative[w])
            event['raw_prediction'] = EVAL_CLASSES[int(np.argmax(event['raw_mean_probability']))]
            trace.append(f"| {event['frame_id']} | {event['raw_prediction']} | "
                         f"{event['quality_weighted_probability'][y]:.4f} | {event['quality_weighted_probability'][z]:.4f} | "
                         f"{event['point_count']} | {event['mean_quality']:.4f} | {event['actual_budget']:.4f} | "
                         f"{event['contribution'][y]:.4f} | {event['contribution'][z]:.4f} | "
                         f"{cumulative[y]:.4f} | {cumulative[z]:.4f} | {EVAL_CLASSES[w]}:{cumulative[w]:.4f} | "
                         f"{event['map_prediction']} |")
        trace.append('')
    (output/'REPRESENTATIVES.md').write_text('\n'.join(trace).rstrip()+'\n')
    write_json(output/'representatives.json', cases)
    for path in (Path(__file__), Path(__file__).parents[1]/'runtime/voxel_map.py'):
        shutil.copy2(path, output/'config'/path.name)
    costs = {'diagnostic_seconds': diagnosis['diagnostic_seconds'], 'upper_bound_seconds': feasibility['seconds'],
             'algorithm_added_compute': 0, 'algorithm_added_state_bytes': 0,
             'algorithm_status': 'unchanged; no candidate run',
             'report_directory_bytes_at_reporting': sum(p.stat().st_size for p in output.rglob('*') if p.is_file())}
    write_json(output/'costs.json', costs)
    print(json.dumps({'methods': results, 'costs': costs, 'candidate_runs': 0}, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--finish', action='store_true', help='Report saved diagnostics without regrouping inputs')
    args = parser.parse_args()
    if not args.finish:
        diagnose(args.source_run, args.output)
    finish_report(args.source_run, args.output)


if __name__ == '__main__':
    main()

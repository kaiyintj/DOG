"""Minimal budget-factor, source-order and fixed-stream confirmation tests.

Use one existing 64-frame cache. Confirmation hypotheses and selections are
frozen from the first 32 frames before the next two frames or labels are used.
The confirmation unit is a voxel hypothesis, not an object or navigation goal.
"""

import argparse
import json
from pathlib import Path
import shutil
import time

import numpy as np

from semantic_mapping.offline.compare_classical_fusion import write_json
from semantic_mapping.offline.compare_scannetpp_fusion import (
    EVAL_CLASSES, UNOBSERVED, segmentation_metrics,
)
from semantic_mapping.offline.fusion_feasibility_benchmark import auc_score, write_rows
from semantic_mapping.offline.fusion_mechanism_probe import make_map
from semantic_mapping.offline.refine_scannetpp_fusion import probability_metrics
from semantic_mapping.runtime.target_confirmation import ConfirmationPolicy, ConfirmationSession


PREFIX = 32
REVIEW_FRAMES = 2
QUERIES = 50
SEEDS = (0, 1, 2)


def collect(frames, parameters, keys):
    index = {tuple(k): i for i, k in enumerate(keys)}
    vm = make_map(parameters)
    records = []
    for number, f in enumerate(frames):
        vm.update(f['points'], f['reliability'], f['logits'],
                  timestamp_sec=float(f['timestamp_sec']),
                  source_id=('scannetpp_iphone', int(f['source_ns'])))
        groups, inverse = np.unique(np.floor(f['points']/vm.voxel_size).astype(int),
                                    axis=0, return_inverse=True)
        count = np.bincount(inverse)
        quality = np.bincount(inverse, weights=np.clip(f['reliability'], 0., 1.)) / count
        group_index = {tuple(k): i for i, k in enumerate(groups)}
        admitted = list(vm.last_effective_updates)
        ids = np.array([index[k] for k in admitted])
        group_ids = np.array([group_index[k] for k in admitted])
        records.append({'ids': ids, 'probability': np.array([vm.last_effective_updates[k][1] for k in admitted]),
                        'budget': np.array([vm.last_effective_updates[k][0] for k in admitted]),
                        'quality': quality[group_ids], 'count': count[group_ids],
                        'timestamp': float(f['timestamp_sec']), 'source_ns': int(f['source_ns'])})
        if number+1 == PREFIX:
            prefix_alpha = np.array([vm.voxels[tuple(k)]['alpha'] if tuple(k) in vm.voxels
                                     else np.full(vm.K, vm.evidence_prior) for k in keys], dtype=float)
    alpha = np.array([vm.voxels[tuple(k)]['alpha'] for k in keys], dtype=float)
    return records, alpha, prefix_alpha


def budget_ablation(records, classes, prior, frame_cap, total_cap, size):
    names = ('full', 'equal_frame', 'quality_only', 'point_support_only',
             'unbounded_point_support', 'without_total_cap')
    evidence = {name: np.zeros((size, classes)) for name in names}
    cap_hits = dict.fromkeys(names, 0)
    for r in records:
        weights = {'full': r['budget'], 'equal_frame': np.ones(len(r['ids'])),
                   'quality_only': r['quality'], 'point_support_only': np.minimum(r['count'], frame_cap),
                   'unbounded_point_support': r['count'] * r['quality'], 'without_total_cap': r['budget']}
        for name, weight in weights.items():
            update = evidence[name][r['ids']] + weight[:, None] * r['probability']
            mass = update.sum(1)
            if name != 'without_total_cap':
                cap_hits[name] += int(np.sum(mass > total_cap-classes*prior))
                update *= np.minimum(1., (total_cap-classes*prior)/mass)[:, None]
            evidence[name][r['ids']] = update
    mass = evidence['full'].sum(1, keepdims=True)
    # Match all readouts to full's prior/mass, so only evidence proportions differ.
    probability = {name: (prior + mass * e / e.sum(1, keepdims=True)) / (classes*prior+mass)
                   for name, e in evidence.items()}
    return probability, evidence, cap_hits


def source_case(frames, parameters, keys, case):
    vm = make_map(parameters)
    order = np.arange(len(frames))
    if case == 'reverse_blocks_of_four':
        order = order.reshape(-1, 4)[:, ::-1].ravel()
    calls = 0
    for number in order:
        f = frames[number]
        repeats = 10 if case != 'reverse_blocks_of_four' and number % 4 == 0 else 1
        for copy in range(repeats):
            source = None if case == 'copies_without_source_identity' else ('scannetpp_iphone', int(f['source_ns']))
            vm.update(f['points'], f['reliability'], f['logits'],
                      timestamp_sec=float(f['timestamp_sec'])+.02*copy, source_id=source)
            calls += 1
    alpha = np.array([vm.voxels[tuple(k)]['alpha'] for k in keys], dtype=float)
    return alpha, calls


def freeze_queries(prefix_alpha, keys, parameters):
    prior, classes = parameters['evidence_prior'], len(EVAL_CLASSES)
    evidence = prefix_alpha-prior
    mass = evidence.sum(1)
    distribution = evidence / np.maximum(mass[:, None], 1e-12)
    posterior = prefix_alpha / prefix_alpha.sum(1, keepdims=True)
    prediction = distribution.argmax(1)
    query = np.flatnonzero((mass >= parameters['query_min_weight_sum'])
                          & (distribution.max(1) >= parameters['query_min_class_prob'])
                          & (prediction < classes-1))
    entropy = -np.sum(posterior*np.log(np.maximum(posterior, 1e-12)), axis=1)/np.log(classes)
    coefficient = parameters['uncertainty_entropy_weight']
    scores = {'posterior': posterior.max(1), 'evidence': distribution.max(1),
              'current_confidence': 1.-coefficient*entropy-(1.-coefficient)*classes/prefix_alpha.sum(1)}
    orders = {'uniform': query.copy()}
    # Lexicographic coordinates make ties independent of annotations.
    lex = np.lexsort((keys[query, 2], keys[query, 1], keys[query, 0]))
    query = query[lex]
    count = min(QUERIES, len(query))
    selected = np.linspace(0, len(query)-1, count, dtype=int)
    orders['uniform'] = np.r_[query[selected], np.delete(query, selected)]
    for name, score in scores.items():
        orders['low_'+name] = query[np.argsort(score[query], kind='stable')]
    for seed in SEEDS:
        orders['random_'+str(seed)] = np.random.default_rng(seed).permutation(query)
    return query, prediction, scores, orders, count


def confirm_queries(records, prefix_alpha, keys, query, prediction, orders, count, parameters):
    policy = ConfirmationPolicy(mode='always', max_sources=REVIEW_FRAMES, max_candidates=1)
    start = records[PREFIX-1]['timestamp']
    baseline_ns = records[PREFIX-1]['source_ns']
    future = records[PREFIX:PREFIX+REVIEW_FRAMES]
    lookup = [{int(v): i for i, v in enumerate(r['ids'])} for r in future]
    statuses, reasons = {}, {}
    requested = sorted(set(int(v) for order in orders.values() for v in order[:count]))
    for i in requested:
        key = tuple(keys[i])
        position = (keys[i]+.5)*parameters['voxel_size']
        session = ConfirmationSession(policy, int(prediction[i]), start, 0., baseline_ns,
                                      unknown_index=len(EVAL_CLASSES)-1)
        session.select({'pos': position, 'voxel_keys': (key,)}, start)
        for r, indices in zip(future, lookup):
            hit = indices.get(i)
            contribution = [] if hit is None else [(key, float(r['budget'][hit]),
                                                   r['probability'][hit], position)]
            session.observe(('scannetpp_iphone', r['source_ns']), r['timestamp'],
                            r['timestamp']-start, contribution, visible=hit is not None)
        reason = session.reason
        session.tick(future[-1]['timestamp'], future[-1]['timestamp']-start)
        statuses[i] = session.status
        reasons[i] = {'status': session.status, 'evidence_reason': reason,
                      'sources_used': session.sources_used, 'valid_sources': session.valid_sources}
    keep = {'none': np.ones(len(keys), dtype=bool)}
    for name, order in orders.items():
        keep[name] = np.ones(len(keys), dtype=bool)
        keep[name][order[:count]] = [statuses[int(i)] == 'confirmed' for i in order[:count]]
    return keep, reasons


def voxel_reference(xyz, bits, canonical, keys, voxel_size):
    index = {tuple(k): i for i, k in enumerate(keys)}
    query_keys, inverse = np.unique(np.floor(xyz/voxel_size).astype(int), axis=0, return_inverse=True)
    lookup = np.fromiter((index.get(tuple(k), -1) for k in query_keys), dtype=int)[inverse]
    valid = (lookup >= 0) & (bits > 0)
    single = valid & ((bits & (bits-1)) == 0)
    low, high, mixed = np.full(len(keys), 8), np.full(len(keys), -1), np.zeros(len(keys), dtype=bool)
    np.minimum.at(low, lookup[single], canonical[single])
    np.maximum.at(high, lookup[single], canonical[single])
    np.logical_or.at(mixed, lookup[valid & ~single], True)
    labels = np.where((low == high) & ~mixed, low, -1)
    return lookup, labels


def compare(source_run, output):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=False)
    config = output/'config'
    config.mkdir()
    protocol = json.loads((source_run/'config/protocol.json').read_text())
    parameters = dict(protocol['parameters'], num_classes=len(EVAL_CLASSES))
    write_json(config/'experiment_intent.json', {
        'source_run': str(source_run), 'frames': protocol['selected_frame_ids'],
        'budget_factors': ['full', 'equal_frame', 'quality_only', 'point_support_only',
                           'unbounded_point_support', 'without_total_cap'],
        'readout': 'All budget-factor distributions matched to full prior and total evidence',
        'sources': 'Every fourth image called 10 times at 20ms cloud spacing with fixed image ID; '
                   'same calls with image ID disabled; reverse blocks of four with original clocks',
        'confirmation': {'prefix_frames': PREFIX, 'fresh_frames': REVIEW_FRAMES,
                         'queries_per_policy': QUERIES, 'random_seeds': SEEDS,
                         'policy': 'Existing ConfirmationSession; always mode; 2-source cap; 1 candidate',
                         'selection': 'Prefix-only scores; no future-visibility or reference filtering',
                         'cost': '50 voxel queries x 2 attempted region/source checks on same 2 images',
                         'no_data_control': 'At evaluation only, match released count within common '
                                            'evaluable cohort using old policy order, never correctness'},
        'scope': 'One scene; no training, parameter search, motion or new model inference',
    })
    for path in (Path(__file__), Path(__file__).parents[1]/'runtime/target_confirmation.py',
                 Path(__file__).parents[1]/'runtime/voxel_map.py'):
        shutil.copy2(path, config/path.name)
    with np.load(source_run/'voxel_probabilities.npz') as a:
        keys, original_full, original_mean = a['voxel_keys'], a['full'], a['arithmetic']
    frames = []
    for frame_id in protocol['selected_frame_ids']:
        with np.load(source_run/'observations'/f'frame_{frame_id:06d}.npz') as a:
            frames.append({k: a[k] for k in ('points', 'logits', 'reliability', 'timestamp_sec', 'source_ns')})
    records, actual_alpha, prefix_alpha = collect(frames, parameters, keys)
    probabilities, evidence, cap_hits = budget_ablation(
        records, len(EVAL_CLASSES), parameters['evidence_prior'], parameters['max_frame_evidence'],
        parameters['max_total_evidence'], len(keys))
    np.testing.assert_allclose(probabilities['full'], original_full, rtol=0., atol=5e-7)
    np.testing.assert_allclose(evidence['equal_frame']/evidence['equal_frame'].sum(1, keepdims=True),
                               original_mean, rtol=0., atol=5e-7)
    source_records = {}
    for case in ('copies_with_source_identity', 'copies_without_source_identity', 'reverse_blocks_of_four'):
        alpha, calls = source_case(frames, parameters, keys, case)
        p = alpha/alpha.sum(1, keepdims=True)
        probabilities[case] = p
        source_records[case] = {'input_calls': calls,
                                'max_probability_difference': float(np.max(np.abs(p-original_full))),
                                'changed_voxels': int(np.sum(p.argmax(1) != original_full.argmax(1))),
                                'max_total_concentration': float(alpha.sum(1).max())}
        if case != 'copies_without_source_identity':
            np.testing.assert_allclose(p, original_full, rtol=0., atol=5e-7)
        print(f'{case}: {calls} calls; changed voxels={source_records[case]["changed_voxels"]}', flush=True)
    query, prediction, scores, orders, count = freeze_queries(prefix_alpha, keys, parameters)
    # Selections above use only the prefix. Fresh semantic measurements enter here.
    keep, reasons = confirm_queries(records, prefix_alpha, keys, query, prediction, orders, count, parameters)
    np.savez_compressed(output/'prefix_confirmation.npz', voxel_keys=keys, prefix_alpha=prefix_alpha,
                        query_indices=query, prediction=prediction,
                        **{'score_'+k: v for k, v in scores.items()},
                        **{'order_'+k: v for k, v in orders.items()},
                        **{'keep_'+k: v for k, v in keep.items()})
    print('Budget outputs and confirmation decisions frozen; evaluating reference.', flush=True)

    with np.load(source_run/'predictions.npz') as a:
        xyz, bits, canonical = a['xyz'], a['label_bits'], a['canonical']
    lookup, labels = voxel_reference(xyz, bits, canonical, keys, parameters['voxel_size'])
    budget_metrics, by_class = [], []
    for name, p in probabilities.items():
        pred = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
        covered = lookup >= 0
        pred[covered] = p.argmax(1)[lookup[covered]]
        r = segmentation_metrics(pred, bits, canonical)
        budget_metrics.append({'method': name, 'mIoU': r['mIoU_known7_all'], 'accuracy': r['accuracy_8_all'],
                               **probability_metrics(p, lookup, bits, canonical)})
        by_class.extend({'method': name, 'class': c, 'IoU': r['per_class_IoU'][i]}
                        for i, c in enumerate(EVAL_CLASSES))
    evaluable = query[labels[query] >= 0]
    correct = prediction[evaluable] == labels[evaluable]
    confirmation_rows = []

    def selection_row(policy, control, retained):
        retained = retained[evaluable]
        return {'policy': policy, 'control': control, 'evaluable_hypotheses': len(evaluable),
                'requested_queries': count if policy != 'none' else 0,
                'attempted_region_source_checks': count*REVIEW_FRAMES if policy != 'none' else 0,
                'released': int(retained.sum()), 'correct_released': int(np.sum(retained & correct)),
                'wrong_released': int(np.sum(retained & ~correct)),
                'correct_withheld': int(np.sum(~retained & correct)),
                'wrong_withheld': int(np.sum(~retained & ~correct)),
                'released_error_rate': float(np.mean(~correct[retained])),
                'correct_retention': float(np.sum(retained & correct)/correct.sum())}

    for name, retained in keep.items():
        confirmation_rows.append(selection_row(name, 'fresh_confirmation' if name != 'none' else 'no_review', retained))
        if name != 'none':
            # This is a post-hoc matched-acceptance evaluation, not an oracle deployed policy.
            excluded = int(np.sum(~retained[evaluable]))
            order = orders[name][labels[orders[name]] >= 0]
            no_data = np.ones(len(keys), dtype=bool)
            no_data[order[:excluded]] = False
            row = selection_row(name, 'old_score_same_acceptance_no_new_data', no_data)
            row['attempted_region_source_checks'] = 0
            row['requested_queries'] = 0
            assert row['released'] == confirmation_rows[-1]['released']
            confirmation_rows.append(row)
    ranking = [{'score': name, 'correctness_AUROC': auc_score(value[evaluable], correct)}
               for name, value in scores.items()]
    write_rows(output/'budget_metrics.csv', budget_metrics)
    write_rows(output/'budget_by_class.csv', by_class)
    write_rows(output/'confirmation_metrics.csv', confirmation_rows)
    write_rows(output/'prefix_ranking.csv', ranking)
    write_json(output/'confirmation_status.json', {str(k): v for k, v in reasons.items()})
    np.savez_compressed(output/'budget_probabilities.npz', voxel_keys=keys, **probabilities)
    summary = {'source_run': str(source_run), 'budget_metrics': budget_metrics, 'budget_cap_hits': cap_hits,
               'max_original_concentration': float(actual_alpha.sum(1).max()),
               'source_tests': source_records, 'prefix_hypotheses': len(query),
               'evaluable_hypotheses': len(evaluable), 'reference_excluded_hypotheses': len(query)-len(evaluable),
               'confirmation_metrics': confirmation_rows, 'prefix_ranking': ranking,
               'elapsed_sec': time.monotonic()-started}
    write_json(output/'summary.json', summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    compare(args.source_run.resolve(), args.output.resolve())


if __name__ == '__main__':
    main()

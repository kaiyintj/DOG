"""One soft-association mechanism on a fixed cache under translation noise.

The baseline is the actual VoxelMap. Equal-frame averaging and its matched-prior
readout share each association's admitted per-frame distributions. Three paired
noise draws are developmental replicates within one scene, not new scenes.
"""

import argparse
import json
from pathlib import Path
import shutil
import time

import numpy as np
from scipy.stats import t as student_t

from semantic_mapping.offline.compare_classical_fusion import write_json
from semantic_mapping.offline.compare_prior_selection import prior_readouts
from semantic_mapping.offline.compare_scannetpp_fusion import (
    EVAL_CLASSES, UNOBSERVED, segmentation_metrics,
)
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.fusion_mechanism_probe import make_map
from semantic_mapping.offline.refine_scannetpp_fusion import probability_metrics
from semantic_mapping.runtime.soft_voxel_fusion import soft_voxel_updates


SIGMAS = (.02, .05)
SEEDS = (0, 1, 2)


def matched_control_intervals(results):
    """Compare full and matched averaging under the same spatial association."""
    clean = results['sigma_00cm_seed_0']
    rows = []
    for sigma in SIGMAS:
        for association in ('hard', 'soft'):
            for domain in ('all', 'common'):
                metric = 'mIoU_' + domain
                values = []
                for seed in SEEDS:
                    current = results[f'sigma_{int(round(100*sigma)):02d}cm_seed_{seed}'][association]
                    baseline = clean[association]
                    values.append(((current['full'][metric] - baseline['full'][metric])
                                   - (current['arithmetic_matched'][metric]
                                      - baseline['arithmetic_matched'][metric])) * 100)
                mean = float(np.mean(values))
                half_width = float(student_t.ppf(.975, len(values)-1)
                                   * np.std(values, ddof=1)/np.sqrt(len(values)))
                rows.append({'sigma_m': sigma, 'association': association, 'domain': domain,
                             'mean_full_minus_matched_retention_pp': mean,
                             'ci95_low_pp': mean-half_width, 'ci95_high_pp': mean+half_width,
                             'seed_0_pp': values[0], 'seed_1_pp': values[1], 'seed_2_pp': values[2]})
    return rows


def fuse(frames, parameters, sigma, seed):
    vm = make_map(parameters)
    hard_mean, soft = {}, {}
    shifts = np.random.default_rng(seed).normal(size=(len(frames), 3)) * sigma
    prior = parameters['evidence_prior']
    cap = parameters['max_total_evidence'] - parameters['num_classes'] * prior
    before, after = 0., 0.
    for frame, shift in zip(frames, shifts):
        points = (frame['points'] + shift).astype(np.float32)
        vm.update(points, frame['reliability'], frame['logits'],
                  timestamp_sec=float(frame['timestamp_sec']),
                  source_id=('scannetpp_iphone', int(frame['source_ns'])))
        keys, inverse = np.unique(np.floor(points / vm.voxel_size).astype(int),
                                  axis=0, return_inverse=True)
        counts = np.bincount(inverse)
        centers = np.column_stack([np.bincount(inverse, weights=points[:, axis]) / counts
                                   for axis in range(3)])
        centroid = {tuple(k): center for k, center in zip(keys, centers)}
        admitted = list(vm.last_effective_updates)
        budgets = np.array([vm.last_effective_updates[k][0] for k in admitted])
        probabilities = np.array([vm.last_effective_updates[k][1] for k in admitted])
        for key, probability in zip(admitted, probabilities):
            value, count = hard_mean.get(key, (np.zeros(vm.K), 0))
            hard_mean[key] = (value + probability, count + 1)
        positions = np.array([centroid[k] for k in admitted])
        targets, amounts, distribution = soft_voxel_updates(
            positions, budgets, probabilities, vm.voxel_size, parameters['max_frame_evidence'])
        before += float(budgets.sum())
        after += float(amounts.sum())
        for key_array, budget, probability in zip(targets, amounts, distribution):
            key = tuple(key_array)
            evidence, mean, count = soft.get(key, (np.zeros(vm.K), np.zeros(vm.K), 0))
            evidence = evidence + budget * probability
            evidence *= min(1., cap / evidence.sum())
            soft[key] = (evidence, mean + probability, count + 1)
    hard_keys = np.array(list(vm.voxels))
    hard_alpha = np.array([v['alpha'] for v in vm.voxels.values()], dtype=float)
    hard_arithmetic = np.array([hard_mean[tuple(k)][0] / hard_mean[tuple(k)][1] for k in hard_keys])
    soft_keys = np.array(list(soft))
    soft_alpha = np.array([prior + v[0] for v in soft.values()])
    soft_arithmetic = np.array([v[1] / v[2] for v in soft.values()])
    output = {}
    for name, keys, alpha, arithmetic in (
            ('hard', hard_keys, hard_alpha, hard_arithmetic),
            ('soft', soft_keys, soft_alpha, soft_arithmetic)):
        readout, _, _ = prior_readouts(alpha, prior, arithmetic)
        np.testing.assert_array_equal(readout['arithmetic'].argmax(1),
                                      readout['arithmetic_matched'].argmax(1))
        assert np.all(alpha.sum(1) <= parameters['max_total_evidence'] + 1e-5)
        output[name] = {'keys': keys, 'alpha': alpha,
                        **{m: readout[m] for m in ('full', 'arithmetic', 'arithmetic_matched')}}
    assert after <= before + 1e-7
    return output, {'frame_evidence_before_split': before, 'frame_evidence_after_target_cap': after,
                    'retained_evidence_fraction': after / before,
                    'translations_m': shifts.tolist()}


def compare(source_run, output):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=False)
    config = output / 'config'
    config.mkdir()
    protocol = json.loads((source_run / 'config/protocol.json').read_text())
    parameters = dict(protocol['parameters'], num_classes=len(EVAL_CLASSES))
    # Freeze the trial before any perturbed prediction or reference-label read.
    intent = {
        'source_run': str(source_run), 'scene_id': protocol['scene_id'],
        'frame_ids': protocol['selected_frame_ids'],
        'mechanism': 'Trilinear splitting of admitted source/voxel evidence; merge before frame cap',
        'translation_sigma_per_axis_m': [0., *SIGMAS], 'seeds': SEEDS,
        'pose_noise': 'One shared xyz translation per frame; same normal draws scaled across levels',
        'fixed_inputs': 'Model posteriors, reliability, image source identity and timestamps unchanged',
        'fixed_parameters': '0.1m grid; existing frame/total evidence caps; no fitted width or threshold',
        'controls': 'Actual hard VoxelMap; shared-distribution equal-frame average; matched prior/mass',
        'primary_endpoint': 'Common-domain known7 mIoU degradation: soft minus hard, relative to clean',
        'interpretation': 'Positive retention differences at both levels support this scene only; '
                          'clean/class/probability losses remain costs. No cross-scene claim.',
        'interval_unit': 'Three paired noise draws in one fixed scene; Student-t 95% interval of mean',
        'scope': 'One mechanism, clean plus two noise levels; no rotation/time/duplicate sweeps or training',
    }
    write_json(config / 'experiment_intent.json', intent)
    for path in (Path(__file__), Path(__file__).parents[1] / 'runtime/soft_voxel_fusion.py'):
        shutil.copy2(path, config / path.name)
    frames = []
    for frame_id in protocol['selected_frame_ids']:
        with np.load(source_run / 'observations' / f'frame_{frame_id:06d}.npz') as a:
            frames.append({k: a[k] for k in ('points', 'logits', 'reliability', 'timestamp_sec', 'source_ns')})
    stamps = np.array([int(f['source_ns']) for f in frames])
    assert np.min(np.diff(stamps)) / 1e9 >= parameters['evidence_decay_reference_sec']
    trials, records = {}, {}
    cases = [(0., 0), *[(sigma, seed) for sigma in SIGMAS for seed in SEEDS]]
    for sigma, seed in cases:
        name = f'sigma_{int(round(100*sigma)):02d}cm_seed_{seed}'
        maps, record = fuse(frames, parameters, sigma, seed)
        trials[name], records[name] = maps, {'sigma_m': sigma, 'seed': seed, **record}
        np.savez_compressed(output / f'{name}.npz',
                            **{association + '_' + k: v for association, arrays in maps.items()
                               for k, v in arrays.items()})
        print(f'{name}: hard={len(maps["hard"]["keys"])} soft={len(maps["soft"]["keys"])} '
              f'elapsed={time.monotonic()-started:.1f}s', flush=True)

    # Check the real baseline before interpreting any result from the candidate.
    clean = trials['sigma_00cm_seed_0']['hard']
    with np.load(source_run / 'voxel_probabilities.npz') as a:
        original_index = {tuple(k): i for i, k in enumerate(a['voxel_keys'])}
        assert set(original_index) == {tuple(k) for k in clean['keys']}
        order = [original_index[tuple(k)] for k in clean['keys']]
        for method in ('full', 'arithmetic'):
            np.testing.assert_allclose(clean[method], a[method][order], rtol=0., atol=5e-7)
    print('Clean hard baseline reproduced; evaluating all predictions frozen above.', flush=True)

    # Reference geometry and labels enter only at evaluation, not association.
    with np.load(source_run / 'predictions.npz') as a:
        xyz, bits, canonical = a['xyz'], a['label_bits'], a['canonical']
    queries, inverse = np.unique(np.floor(xyz / parameters['voxel_size']).astype(int),
                                 axis=0, return_inverse=True)
    lookup, common = {}, bits > 0
    for name, maps in trials.items():
        for association, arrays in maps.items():
            index = {tuple(k): i for i, k in enumerate(arrays['keys'])}
            query_lookup = np.fromiter((index.get(tuple(k), -1) for k in queries), dtype=int)
            ids = query_lookup[inverse]
            lookup[(name, association)] = ids
            common &= ids >= 0
    probability_bits = np.where(common, bits, 0)
    rows, per_class, results = [], [], {}
    for name, maps in trials.items():
        results[name] = {}
        for association, arrays in maps.items():
            ids = lookup[(name, association)]
            covered = ids >= 0
            results[name][association] = {}
            for method in ('full', 'arithmetic', 'arithmetic_matched'):
                p = arrays[method]
                prediction = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
                prediction[covered] = p.argmax(1)[ids[covered]]
                metrics = segmentation_metrics(prediction, bits, canonical)
                same_domain = segmentation_metrics(prediction[common], bits[common], canonical[common])
                scores = probability_metrics(p, ids, probability_bits, canonical)
                row = {'case': name, 'sigma_m': records[name]['sigma_m'], 'seed': records[name]['seed'],
                       'association': association, 'method': method,
                       'mIoU_all': metrics['mIoU_known7_all'], 'accuracy_all': metrics['accuracy_8_all'],
                       'coverage': metrics['coverage'], 'common_vertices': int(common.sum()),
                       'mIoU_common': same_domain['mIoU_known7_all'],
                       'accuracy_common': same_domain['accuracy_8_all'], **scores}
                rows.append(row)
                per_class.extend({'case': name, 'association': association, 'method': method,
                                  'class': c, 'IoU_all': metrics['per_class_IoU'][i],
                                  'IoU_common': same_domain['per_class_IoU'][i]}
                                 for i, c in enumerate(EVAL_CLASSES))
                results[name][association][method] = row
    differences, intervals = [], []
    clean_results = results['sigma_00cm_seed_0']
    for sigma in SIGMAS:
        for seed in SEEDS:
            name = f'sigma_{int(round(100*sigma)):02d}cm_seed_{seed}'
            for method in ('full', 'arithmetic_matched'):
                for domain in ('all', 'common'):
                    metric = 'mIoU_' + domain
                    soft = results[name]['soft'][method][metric]
                    hard = results[name]['hard'][method][metric]
                    clean_soft = clean_results['soft'][method][metric]
                    clean_hard = clean_results['hard'][method][metric]
                    differences.append({'sigma_m': sigma, 'seed': seed, 'method': method, 'domain': domain,
                                        'soft_minus_hard_pp': (soft-hard)*100,
                                        'hard_degradation_pp': (hard-clean_hard)*100,
                                        'soft_degradation_pp': (soft-clean_soft)*100,
                                        'retention_difference_pp': ((soft-clean_soft)-(hard-clean_hard))*100})
        for method in ('full', 'arithmetic_matched'):
            for domain in ('all', 'common'):
                values = np.array([r['retention_difference_pp'] for r in differences
                                   if r['sigma_m']==sigma and r['method']==method and r['domain']==domain])
                mean = float(values.mean())
                half_width = float(student_t.ppf(.975, len(values)-1)*values.std(ddof=1)/np.sqrt(len(values)))
                intervals.append({'sigma_m': sigma, 'method': method, 'domain': domain,
                                  'mean_retention_difference_pp': mean, 'ci95_low_pp': mean-half_width,
                                  'ci95_high_pp': mean+half_width, 'paired_draws': len(values)})
    write_rows(output / 'metrics.csv', rows)
    write_rows(output / 'by_class.csv', per_class)
    write_rows(output / 'paired_differences.csv', differences)
    write_rows(output / 'retention_intervals.csv', intervals)
    control_intervals = matched_control_intervals(results)
    write_rows(output / 'matched_control_intervals.csv', control_intervals)
    write_json(output / 'summary.json', {'intent': intent, 'trials': records, 'metrics': results,
                                        'retention_intervals': intervals,
                                        'matched_control_intervals': control_intervals,
                                        'common_vertices': int(common.sum()),
                                        'elapsed_sec': time.monotonic()-started})
    print(json.dumps({'clean': clean_results, 'retention_intervals': intervals},
                     ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    compare(args.source_run.resolve(), args.output.resolve())


if __name__ == '__main__':
    main()

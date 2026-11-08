"""One fixed semantic-affinity experiment on an existing ScanNet++ cache.

Reuse measured geometry, colors and frozen fusion outputs. No model inference,
view replay, parameter search or online node changes are involved.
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
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.refine_scannetpp_fusion import probability_metrics
from semantic_mapping.runtime.bounded_view_fusion import (
    regularize_evidence, semantic_compatible_kernel, surface_kernel,
)


def run(source_run, output):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=False)
    config = output / 'config'
    config.mkdir()
    protocol = json.loads((source_run / 'shared_input/config/protocol.json').read_text())
    prior = protocol['parameters']['evidence_prior']
    voxel_size = protocol['parameters']['voxel_size']
    # Record the only candidate before computing predictions or reading labels.
    intent = {
        'source_run': str(source_run), 'scene_id': protocol['scene_id'],
        'frames': len(protocol['selected_frame_ids']),
        'hypothesis': 'Class-distribution affinity reduces cross-boundary spatial transfer.',
        'rule': 'K_ij *= (sum_c sqrt(m_ic * m_jc)) ** 2; row-normalize; mix once at 0.5',
        'full_distribution': '(alpha - prior) / sum(alpha - prior)',
        'arithmetic_control': 'Same affinity rule using arithmetic probabilities',
        'parameters': 'Existing RGB/geometric kernel unchanged; no new fitted parameter',
        'sources': {
            'semantic_consistent_primitives': 'https://arxiv.org/html/2509.11964v2#S4',
            'geometry_appearance_regularization': 'https://arxiv.org/html/1609.05130v2',
        },
        'scope': 'A fixed affinity adaptation, not an E2-BKI reproduction or independent test.',
    }
    write_json(config / 'experiment_intent.json', intent)
    for source in (Path(__file__), Path(__file__).parents[1] / 'runtime/bounded_view_fusion.py'):
        shutil.copy2(source, config / source.name)

    with np.load(source_run / 'shared_input/voxel_probabilities.npz') as a:
        keys, alpha = a['voxel_keys'], a['alpha'].astype(np.float64)
        probability = {name: a[name] for name in ('full', 'arithmetic')}
    with np.load(source_run / 'appearance/voxel_probabilities.npz') as a:
        np.testing.assert_array_equal(keys, a['voxel_keys'])
        positions, colors = a['measured_centroids'], a['observed_colors']
        probability.update({name: a[name] for name in
                            ('full_surface_rgb', 'arithmetic_surface_rgb')})
    kernel = surface_kernel(positions, voxel_size, colors)
    plain_alpha = regularize_evidence(alpha, prior, kernel)
    np.testing.assert_allclose(plain_alpha / plain_alpha.sum(1, keepdims=True),
                               probability['full_surface_rgb'], atol=1e-7)
    evidence = alpha - prior
    full_kernel = semantic_compatible_kernel(kernel, evidence / evidence.sum(1, keepdims=True))
    candidate_alpha = regularize_evidence(alpha, prior, full_kernel)
    probability['full_surface_compatible'] = candidate_alpha / candidate_alpha.sum(1, keepdims=True)
    mean = probability['arithmetic']
    arithmetic_kernel = semantic_compatible_kernel(kernel, mean)
    probability['arithmetic_surface_compatible'] = .5 * mean + .5 * (arithmetic_kernel @ mean)
    np.testing.assert_allclose(candidate_alpha.sum(1), alpha.sum(1), atol=1e-6)
    for p in probability.values():
        assert np.isfinite(p).all() and (p >= 0).all()
        np.testing.assert_allclose(p.sum(1), 1., atol=1e-6)
    print('One candidate and matched arithmetic control computed; evaluating fixed reference.', flush=True)

    # All candidate predictions above are frozen before reference labels enter.
    with np.load(source_run / 'appearance/predictions.npz') as a:
        xyz, bits, canonical, covered = a['xyz'], a['label_bits'], a['canonical'], a['covered']
    index = {tuple(k): i for i, k in enumerate(keys)}
    lookup = np.fromiter((index.get(tuple(k), -1) for k in np.floor(xyz / voxel_size).astype(int)),
                         dtype=int, count=len(xyz))
    np.testing.assert_array_equal(covered, lookup >= 0)
    results, metrics, by_class, predictions = {}, [], [], {}
    for name, p in probability.items():
        pred = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
        pred[covered] = p.argmax(1)[lookup[covered]]
        result = segmentation_metrics(pred, bits, canonical)
        result.update(probability_metrics(p, lookup, bits, canonical))
        results[name], predictions[name] = result, pred
        metrics.append({'method': name, **{k: v for k, v in result.items()
                                          if k not in ('confusion', 'per_class_IoU')}})
        by_class.extend({'method': name, 'class': c, 'IoU_all': result['per_class_IoU'][i]}
                        for i, c in enumerate(EVAL_CLASSES))
    write_rows(output / 'final_metrics.csv', metrics)
    write_rows(output / 'by_class_metrics.csv', by_class)
    write_json(output / 'summary.json', {'intent': intent, 'methods': results,
                                        'elapsed_sec': time.monotonic() - started})
    np.savez_compressed(output / 'voxel_probabilities.npz', voxel_keys=keys,
                        candidate_alpha=candidate_alpha, **probability)
    np.savez_compressed(output / 'predictions.npz', **predictions)
    print(json.dumps(metrics, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.source_run.resolve(), args.output.resolve())


if __name__ == '__main__':
    main()

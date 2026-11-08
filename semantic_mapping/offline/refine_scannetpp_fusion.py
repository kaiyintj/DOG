"""Replay one fixed ScanNet++ input through fixed fusion refinements.

First run compare_scannetpp_fusion with the common desk -> table projection.
This replay does not train, select frames or search hyperparameters. Reference
labels enter only after all candidate probabilities have been computed.
"""

import argparse
import json
from pathlib import Path
import shutil
import time

import cv2
import numpy as np

from semantic_mapping.offline.compare_classical_fusion import METHODS, write_json
from semantic_mapping.offline.compare_scannetpp_fusion import (
    EVAL_CLASSES, UNOBSERVED, decode_video, read_cameras, read_video_frame,
    segmentation_metrics,
)
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.fusion_mechanism_probe import make_map
from semantic_mapping.runtime.bounded_view_fusion import (
    BoundedViewEvidence, geometric_quality, regularize_evidence, surface_kernel,
)


EXTRA_METHODS = ('quality_tempered', 'view_bounded', 'view_bounded_surface',
                 'arithmetic_surface', 'full_surface', 'full_surface_rgb',
                 'arithmetic_surface_rgb')
SOURCES = {
    'view_bias_and_weighting': 'https://arxiv.org/html/2311.10018v1#S5',
    'spatial_kernel_and_boundary_tradeoff': 'https://arxiv.org/html/1909.04631v2#S6',
    'soft_evidence_spatial_fusion': 'https://arxiv.org/html/2310.16020v3#S4',
    'appearance_affinity': 'https://arxiv.org/html/1609.05130v2#S3.SS4',
}


def probability_metrics(probability, lookup, bits, canonical):
    # Use one identical covered, unambiguous reference subset for every method.
    valid = (lookup >= 0) & (bits > 0) & ((bits & (bits - 1)) == 0)
    p, truth = probability[lookup[valid]], canonical[valid]
    wrong = p.argmax(1) != truth
    return {
        'probability_reference_vertices': int(valid.sum()),
        'NLL': float(-np.log(np.maximum(p[np.arange(len(p)), truth], 1e-12)).mean()),
        'Brier': float(np.sum((p - np.eye(p.shape[1])[truth]) ** 2, axis=1).mean()),
        'high_confidence_wrong_0_7': int(np.sum(wrong & (p.max(1) >= .7))),
    }


def plot_results(output, results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    names = ['full', 'arithmetic', *EXTRA_METHODS]
    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    for ax, metric, title in zip(axes, ('mIoU_known7_all', 'accuracy_8_all'),
                                 ('Known-7 mIoU', '8-class accuracy')):
        ax.barh(names, [results[m][metric] * 100 for m in names])
        ax.set_xlabel('% | fixed full reference domain')
        ax.set_title(title)
        for y, method in enumerate(names):
            ax.text(results[method][metric] * 100 + .15, y,
                    f'{results[method][metric]*100:.3f}', va='center')
        ax.set_xlim(0, max(results[m][metric] * 100 for m in names) + 6)
    fig.suptitle('ScanNet++ 06b5863f73 | 64 shared frames | fixed-rule development comparison')
    fig.tight_layout()
    fig.savefig(output / 'comparison.png', dpi=140)
    plt.close(fig)


def run(source_run, original_run, output):
    started = time.monotonic()
    output.mkdir(parents=True, exist_ok=True)
    if (output / 'summary.json').exists():
        raise ValueError('Use a new output directory for a new comparison')
    config = output / 'config'
    config.mkdir(exist_ok=True)
    protocol = json.loads((source_run / 'config/protocol.json').read_text())
    original_protocol = json.loads((original_run / 'config/protocol.json').read_text())
    for name in ('scene_id', 'selected_frame_ids', 'depth_stride', 'model_identifier', 'parameters'):
        if protocol[name] != original_protocol[name]:
            raise ValueError('Mapping-only control changed another input: ' + name)
    parameters = dict(protocol['parameters'], num_classes=len(EVAL_CLASSES))
    prior, voxel_size = parameters['evidence_prior'], parameters['voxel_size']
    with np.load(source_run / 'voxel_probabilities.npz') as a:
        keys = [tuple(k) for k in a['voxel_keys']]
        probabilities = {m: a[m] for m in METHODS}
        original_alpha = a['alpha']
    index = {k: i for i, k in enumerate(keys)}
    centers_sum, counts = np.zeros((len(keys), 3)), np.zeros(len(keys))
    color_sum = np.zeros((len(keys), 3))
    vm = make_map(parameters)
    views = BoundedViewEvidence(voxel_size, len(EVAL_CLASSES), prior,
                                parameters['max_frame_evidence'], parameters['max_total_evidence'])
    iphone = Path(protocol['dataset']) / 'data' / protocol['scene_id'] / 'iphone'
    cameras = read_cameras(iphone)
    first_camera = cameras[protocol['selected_frame_ids'][0]]['camera']
    video = decode_video(iphone / 'rgb.mkv', protocol['selected_frame_ids'],
                         first_camera['width'], first_camera['height'])
    for number, frame_id in enumerate(protocol['selected_frame_ids'], 1):
        with np.load(source_run / 'observations' / f'frame_{frame_id:06d}.npz') as a:
            points, logits = a['points'], a['logits']
            quality = geometric_quality(a['reliability'], logits, parameters['semantic_confidence_floor'])
            vm.update(points, quality, logits, timestamp_sec=float(a['timestamp_sec']),
                      source_id=('scannetpp_iphone', int(a['source_ns'])))
        pose = cameras[frame_id]
        origin = -pose['translation'] @ pose['rotation']
        camera = pose['camera']
        rgb = read_video_frame(video, camera['width'], camera['height'])
        local = points.astype(float) @ pose['rotation'].T + pose['translation']
        uv = cv2.projectPoints(local, np.zeros(3), np.zeros(3), camera['K'],
                                camera['distortion'])[0][:, 0].astype(np.float32)
        colors = cv2.remap(rgb, uv[:, 0:1], uv[:, 1:2], cv2.INTER_LINEAR)[:, 0] / 255.
        for key, (budget, probability) in vm.last_effective_updates.items():
            views.observe(key, probability, budget, origin)
        ids = np.fromiter((index[tuple(k)] for k in np.floor(points / voxel_size).astype(int)),
                          dtype=int, count=len(points))
        counts += np.bincount(ids, minlength=len(keys))
        for axis in range(3):
            centers_sum[:, axis] += np.bincount(ids, weights=points[:, axis], minlength=len(keys))
            color_sum[:, axis] += np.bincount(ids, weights=colors[:, axis], minlength=len(keys))
        if number % 16 == 0:
            print(f'replay {number}/{len(protocol["selected_frame_ids"])} frames', flush=True)
    video['capture'].release()
    if set(vm.voxels) != set(keys):
        raise ValueError('Candidate geometric coverage differs from shared input')
    alpha_quality = np.array([vm.voxels[k]['alpha'] for k in keys])
    alpha_view = views.alpha(keys)
    kernel = surface_kernel(centers_sum / counts[:, None], voxel_size)
    alpha_surface = regularize_evidence(alpha_view, prior, kernel)
    alphas = dict(zip(EXTRA_METHODS[:3], (alpha_quality, alpha_view, alpha_surface)))
    alphas['full_surface'] = regularize_evidence(original_alpha, prior, kernel)
    rgb_kernel = surface_kernel(centers_sum / counts[:, None], voxel_size, color_sum / counts[:, None])
    alphas['full_surface_rgb'] = regularize_evidence(original_alpha, prior, rgb_kernel)
    probabilities.update({name: alpha / alpha.sum(1, keepdims=True) for name, alpha in alphas.items()})
    probabilities['arithmetic_surface'] = .5 * probabilities['arithmetic'] + .5 * (kernel @ probabilities['arithmetic'])
    probabilities['arithmetic_surface_rgb'] = .5 * probabilities['arithmetic'] + .5 * (rgb_kernel @ probabilities['arithmetic'])
    for p in probabilities.values():
        if not (np.isfinite(p).all() and (p >= 0).all() and np.allclose(p.sum(1), 1.)):
            raise ValueError('Invalid candidate distribution')
    for alpha in alphas.values():
        if np.any(alpha.sum(1) > parameters['max_total_evidence'] + 1e-4):
            raise ValueError('Candidate exceeded total evidence budget')

    # Evaluation starts here: annotations and reference xyz were not used above.
    with np.load(source_run / 'predictions.npz') as a:
        xyz, bits, canonical = a['xyz'], a['label_bits'], a['canonical']
        covered = a['covered']
    lookup = np.fromiter((index.get(tuple(k), -1) for k in np.floor(xyz / voxel_size).astype(int)),
                         dtype=int, count=len(xyz))
    np.testing.assert_array_equal(covered, lookup >= 0)
    results, rows, per_class, predictions = {}, [], [], {}
    for method, p in probabilities.items():
        pred = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
        pred[covered] = p.argmax(1)[lookup[covered]]
        result = segmentation_metrics(pred, bits, canonical)
        result.update(probability_metrics(p, lookup, bits, canonical))
        results[method], predictions[method] = result, pred
        rows.append({'method': method, **{k: v for k, v in result.items() if k not in ('confusion', 'per_class_IoU')}})
        per_class.extend({'method': method, 'class': c, 'IoU_all': result['per_class_IoU'][i]}
                         for i, c in enumerate(EVAL_CLASSES))
    write_rows(output / 'final_metrics.csv', rows)
    write_rows(output / 'by_class_metrics.csv', per_class)
    write_json(output / 'confusion_matrices.json', {m: r['confusion'] for m, r in results.items()})
    np.savez_compressed(output / 'voxel_probabilities.npz', voxel_keys=np.array(keys),
                        measured_centroids=centers_sum / counts[:, None],
                        observed_colors=color_sum / counts[:, None],
                        **probabilities, **{m + '_alpha': a for m, a in alphas.items()})
    np.savez_compressed(output / 'predictions.npz', xyz=xyz, label_bits=bits, canonical=canonical,
                        covered=covered, **predictions)
    original = json.loads((original_run / 'summary.json').read_text())['methods']
    record = {
        'original_run': str(original_run), 'shared_run': str(source_run),
        'parameters_fixed_before_replay': {
            'quality': 'sqrt(clip(original_quality / original_semantic_factor, 0, 1))',
            'view_azimuth_elevation_deg': 45, 'view_range_bin_m': .5,
            'view_cell_evidence_cap': views.cell_budget,
            'surface_radius_voxels': 2.5, 'surface_spatial_sigma_voxels': 1.5,
            'surface_plane_sigma_voxels': .5, 'surface_normal_power': 4, 'surface_mix': .5,
            'surface_iterations': 1,
            'surface_rgb_sigma': .15,
        },
        'sources': SOURCES, 'methods': results, 'original_methods': original,
        'elapsed_sec': time.monotonic() - started,
    }
    write_json(output / 'summary.json', record)
    write_json(config / 'candidate_protocol.json', {k: v for k, v in record.items()
                                                   if k not in ('methods', 'original_methods')})
    for path in (Path(__file__), Path(__file__).parents[1] / 'runtime/bounded_view_fusion.py',
                 Path(__file__).parents[1] / 'runtime/semantic_profile.py'):
        shutil.copy2(path, config / path.name)
    lines = ['# ScanNet++ 固定输入的最小方法改进', '',
             '仅一个场景、原有固定 64 帧；本批次是开发探索，未作独立泛化验收。',
             '先共同修正 ADE20K desk→table 映射，再在相同新后验上比较融合。未按标签选点或删类。', '',
             '## 固定改动与来源', '',
             '- quality_tempered：剥离熵权重，几何质量取平方根；保留帧内有限点支持、源接纳和总浓度上限。',
             '- view_bounded：在上一项基础上，45°方向与0.5 m距离分组，每组证据上限12，汇总后仍限200总浓度。',
             '- view_bounded_surface：再作一次局部几何核混合；只用观测点质心拟合法向，保持每个体素证据量和覆盖不变。',
             '- arithmetic_surface：算术平均使用相同几何核的强对照，检查收益是否主要来自通用平滑。',
             '- full_surface：保留原质量与原有界融合，只加入相同几何核；本分支是在首轮去熵候选变差后补充，没有改核参数。',
             '- full_surface_rgb / arithmetic_surface_rgb：再加入实测RGB颜色核（尺度0.15），减少跨外观边界传播；两者使用同一核。此分支在纯几何核损伤table后补充，几何参数保持不变。',
             '以上为借鉴思想后的固定规则适配，未训练或完整复现 GLFS/BKI/ConvBKI。每轮新增机制的参数在该轮前固定，按前轮结果补充分支；没有网格搜索，本场景是开发材料而非盲测。',
             *[f'- [{name}]({url})' for name, url in SOURCES.items()], '',
             '## 同映射、同输入结果', '',
             '| 方法 | 七类mIoU | 八类准确率 | NLL（共同覆盖） | Brier（共同覆盖） | 高置信错误≥0.7 |',
             '|---|---:|---:|---:|---:|---:|']
    for m, r in results.items():
        lines.append(f'| {m} | {r["mIoU_known7_all"]*100:.3f}% | {r["accuracy_8_all"]*100:.3f}% | '
                     f'{r["NLL"]:.4f} | {r["Brier"]:.4f} | {r["high_confidence_wrong_0_7"]} |')
    lines += ['', '## 映射收益单列', '',
              '| 版本 | 完整方法七类mIoU | 完整方法八类准确率 |', '|---|---:|---:|',
              f'| 原始映射 | {original["full"]["mIoU_known7_all"]*100:.3f}% | {original["full"]["accuracy_8_all"]*100:.3f}% |',
              f'| 共同修正desk映射 | {results["full"]["mIoU_known7_all"]*100:.3f}% | {results["full"]["accuracy_8_all"]*100:.3f}% |', '',
              '评价沿用原批次的全域网格顶点，未覆盖计FN；概率评分使用共同已覆盖、单标签顶点。',
              '颜色来自原RGB视频对实测点的投影，法向来自实测点质心；未使用标注网格的颜色、法向或语义作为预测输入。全部候选结果保留；不以单场景结果声称概率校准或跨场景优势。',
              '本次没有替换在线融合节点，也没有运行ROS、导航或硬件。候选由独立模块实现，便于继续接入和回放。', '',
              '## 复现与文件', '', '```bash', 'cd /home/yk/ws/src/semantic_mapping',
              'python3 -m semantic_mapping.offline.refine_scannetpp_fusion \\',
              f'  --source-run {source_run} \\', f'  --original-run {original_run} \\',
              '  --output /tmp/scannetpp_refinement_replay', '```', '',
              f'共同映射的实际模型推理与六方法比较：{source_run}。本目录保存候选结果、逐类表、混淆、概率和源代码。', '']
    (output / 'README.md').write_text('\n'.join(lines))
    plot_results(output, results)
    write_json(output / 'run_status.json', {'status': 'completed', 'frames': len(protocol['selected_frame_ids'])})
    print(json.dumps(rows, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-run', type=Path, required=True)
    parser.add_argument('--original-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    run(args.source_run.resolve(), args.original_run.resolve(), args.output.resolve())


if __name__ == '__main__':
    main()

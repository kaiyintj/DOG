"""Small, matched RGB-D fusion comparison on a local ScanNet++ scene.

Uses the existing indoor7 checkpoint/profile and runtime VoxelMap unchanged.
The classical rules share its accepted source/voxel frame posterior. This is
a custom seven-class-plus-other experiment, not the official top100 benchmark.
"""

import argparse
from datetime import datetime
import json
from pathlib import Path
import shutil
import time
from zoneinfo import ZoneInfo

import cv2
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import yaml

from semantic_mapping.offline.compare_classical_fusion import (
    ClassicalPool, METHODS, NAMES, write_json,
)
from semantic_mapping.offline.fusion_feasibility_benchmark import write_rows
from semantic_mapping.offline.segformer_image import _load_model
from semantic_mapping.runtime.reliability_factors import (
    combine_reliability, compute_density_reliability, compute_motion_reliability,
    compute_range_reliability, compute_semantic_reliability,
)
from semantic_mapping.runtime.semantic_profile import open_profile
from semantic_mapping.runtime.voxel_map import VoxelMap


# Freeze the dataset ontology before running inference or examining scores.
# All methods share the current checkpoint lookup, including desk -> table.
GT_ALIASES = {
    'floor': 0, 'wall': 1, 'door': 2, 'chair': 3,
    'table': 4, 'coffee table': 4, 'desk': 4, 'study table': 4,
    'shelf': 5, 'bookcase': 5, 'bed': 6,
}
EVAL_CLASSES = ('floor', 'wall', 'door', 'chair', 'table', 'shelf', 'bed', 'other')
UNOBSERVED = 8
SOURCES = {
    'dataset_format': 'https://scannetpp.mlsg.cit.tum.de/scannetpp/documentation',
    'depth_decoder': 'https://github.com/scannetpp/scannetpp/blob/main/iphone/prepare_iphone_data.py',
    'camera_convention': 'https://github.com/scannetpp/scannetpp/blob/main/common/utils/colmap.py',
    'multilabel_top1': 'https://github.com/scannetpp/scannetpp/blob/main/semantic/utils/confmat.py',
    'imu_conversion': 'https://developer.apple.com/documentation/coremotion/cmdevicemotion',
}


def read_vertices(path):
    """Read the fixed-width vertex block of the supplied binary PLY meshes."""
    types = {'float': '<f4', 'uchar': 'u1', 'int': '<i4'}
    with Path(path).open('rb') as stream:
        if stream.readline().strip() != b'ply':
            raise ValueError('Not a PLY mesh')
        properties, count, in_vertices = [], None, False
        for raw in stream:
            line = raw.decode('ascii').strip().split()
            if line[:1] == ['format'] and line[1] != 'binary_little_endian':
                raise ValueError('Expected binary_little_endian ScanNet++ mesh')
            if line[:1] == ['element']:
                in_vertices = line[1] == 'vertex'
                if in_vertices:
                    count = int(line[2])
            if line[:1] == ['property'] and in_vertices:
                properties.append((line[2], types[line[1]]))
            if line == ['end_header']:
                break
        data = np.fromfile(stream, dtype=np.dtype(properties), count=count)
    if len(data) != count:
        raise ValueError('Truncated mesh vertices')
    return data


def read_cameras(iphone):
    """Return scan-aligned COLMAP cameras, using world-to-camera qvec/tvec."""
    cameras, frames = {}, {}
    for line in (iphone / 'colmap/cameras.txt').read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        v = line.split()
        if v[1] != 'OPENCV':
            raise ValueError('This adapter expects the released iPhone OPENCV camera')
        fx, fy, cx, cy, *distortion = map(float, v[4:])
        cameras[int(v[0])] = {
            'width': int(v[2]), 'height': int(v[3]),
            'K': np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]]),
            'distortion': np.asarray(distortion),
        }
    with (iphone / 'colmap/images.txt').open() as stream:
        while True:
            line = stream.readline()
            if not line:
                break
            if not line.strip() or line.startswith('#'):
                continue
            v = line.split()
            stream.readline()  # 2D feature tracks are not semantic inputs.
            frame_id = int(Path(v[9]).stem.split('_')[-1])
            q = list(map(float, v[1:5]))
            frames[frame_id] = {
                'camera': cameras[int(v[8])],
                'rotation': Rotation.from_quat([*q[1:], q[0]]).as_matrix(),
                'translation': np.asarray(v[5:8], dtype=float),
            }
    return frames


def select_frames(frames, poses, count):
    """Take registered frames nearest uniformly spaced source timestamps."""
    ids = np.array(sorted(frames), dtype=int)
    stamps = np.array([poses[f'frame_{i:06d}']['timestamp'] for i in ids])
    targets = np.linspace(stamps[0], stamps[-1], min(count, len(ids)))
    indices = [int(np.argmin(np.abs(stamps - t))) for t in targets]
    selected = ids[np.unique(indices)].tolist()
    if len(selected) != min(count, len(ids)):
        raise ValueError('Time sampling produced duplicate frames')
    return selected


def read_depth_frames(path, selected):
    """Decode only selected per-frame LZ4 uint16-mm payloads in this release."""
    import lz4.block

    selected = set(selected)
    result, frame_id = {}, 0
    with Path(path).open('rb') as stream:
        while True:
            header = stream.read(4)
            if not header:
                break
            size = int.from_bytes(header, 'little')
            if frame_id in selected:
                raw = lz4.block.decompress(
                    stream.read(size), uncompressed_size=192 * 256 * 2)
                result[frame_id] = np.frombuffer(raw, dtype='<u2').reshape(192, 256).copy()
            else:
                stream.seek(size, 1)
            frame_id += 1
    if set(result) != selected:
        raise ValueError('Selected depth frames are missing')
    return result, frame_id


def reference_labels(scene):
    """Preserve all projected object labels at overlapping annotated segments."""
    mesh = read_vertices(scene / 'scans/mesh_aligned_0.05.ply')
    xyz = np.column_stack([mesh[n] for n in ('x', 'y', 'z')]).astype(np.float32)
    rgb = np.column_stack([mesh[n] for n in ('red', 'green', 'blue')])
    segments = np.asarray(json.loads((scene / 'scans/segments.json').read_text())['segIndices'])
    groups = json.loads((scene / 'scans/segments_anno.json').read_text())['segGroups']
    if len(segments) != len(xyz):
        raise ValueError('Segment labels and mesh vertex count differ')
    size = int(segments.max()) + 1
    bits, first = np.zeros(size, dtype=np.uint16), np.full(size, -1, dtype=np.int8)
    raw_mapping = {}
    for group in groups:
        label = group['label'].strip().lower()
        class_id = GT_ALIASES.get(label, 7)
        raw_mapping[label] = EVAL_CLASSES[class_id]
        indices = np.asarray(group['segments'], dtype=int)
        indices = indices[(indices >= 0) & (indices < size)]
        unassigned = first[indices] < 0
        first[indices[unassigned]] = class_id
        bits[indices] |= np.uint16(1 << class_id)
    bits, first = bits[segments], first[segments]
    mask_path = scene / 'scans/mesh_aligned_0.05_mask.txt'
    if mask_path.stat().st_size:
        anonymous = np.atleast_1d(np.loadtxt(mask_path, dtype=int))
        bits[anonymous], first[anonymous] = 0, -1
    return xyz, rgb, bits, first, raw_mapping


def segmentation_metrics(prediction, label_bits, canonical):
    """Fixed-domain top1 confusion: missing map output remains a false negative.

    Matching any acceptable GT is correct, as in the official top1 rule; an
    incorrect prediction is paired with the first annotated mapped label.
    Unlike a seven-class-only crop, other objects contribute false positives.
    """
    prediction = np.asarray(prediction, dtype=int)
    label_bits, canonical = np.asarray(label_bits), np.asarray(canonical)
    valid = label_bits > 0
    p, bits, gt = prediction[valid], label_bits[valid], canonical[valid].copy()
    hit = (bits & (1 << p)) != 0
    gt[hit] = p[hit]
    confusion = np.bincount(gt * 9 + p, minlength=8 * 9).reshape(8, 9)
    tp = np.diag(confusion[:, :8]).astype(float)
    union = confusion.sum(1) + confusion[:, :8].sum(0) - tp
    iou = np.divide(tp, union, out=np.full(8, np.nan), where=union > 0)
    covered = p != UNOBSERVED
    known = (bits & 127) != 0
    return {
        'reference_vertices': int(valid.sum()),
        'covered_vertices': int(covered.sum()),
        'coverage': float(covered.mean()),
        'correct_vertices': int(hit.sum()),
        'accuracy_8_all': float(hit.mean()),
        'accuracy_8_covered': float(hit[covered].mean()) if covered.any() else None,
        'accuracy_known7_all': float(hit[known].mean()) if known.any() else None,
        'mIoU_known7_all': float(np.nanmean(iou[:7])),
        'mIoU_8_all': float(np.nanmean(iou)),
        'per_class_IoU': [float(v) if np.isfinite(v) else None for v in iou],
        'confusion': confusion.tolist(),
    }


def decode_video(path, selected, width, height, gray=False):
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise RuntimeError(f'Cannot decode video: {path}')
    if int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) <= max(selected):
        raise ValueError('Selected source index exceeds video length')
    return {'capture': capture, 'frames': iter(selected)}


def read_video_frame(process, width, height, gray=False):
    frame_id = next(process['frames'])
    capture = process['capture']
    if not capture.set(cv2.CAP_PROP_POS_FRAMES, frame_id):
        raise RuntimeError(f'Cannot seek source frame {frame_id}')
    ok, image = capture.read()
    if not ok or int(round(capture.get(cv2.CAP_PROP_POS_FRAMES))) != frame_id + 1:
        raise RuntimeError(f'Video decoder did not return exact source frame {frame_id}')
    image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY if gray else cv2.COLOR_BGR2RGB)
    if image.shape[:2] != (height, width):
        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_NEAREST if gray else cv2.INTER_LINEAR)
    return image


def make_observation(rgb, mask, depth, camera, pose, motion_samples, model_parts, profile, parameters, stride):
    torch, functional, processor, model, device, _ = model_parts
    inputs = processor(images=Image.fromarray(rgb), return_tensors='pt')
    inputs = {n: v.to(device) for n, v in inputs.items()}
    with torch.inference_mode():
        native = torch.softmax(model(**inputs).logits.float(), dim=1)
        posterior = profile.project_probabilities(native)
        posterior = functional.interpolate(
            posterior, size=depth.shape, mode='bilinear', align_corners=False)
        posterior /= posterior.sum(dim=1, keepdim=True).clamp_min(1e-12)
    probability = posterior[0].permute(1, 2, 0).cpu().numpy()[::stride, ::stride]
    v, u = np.mgrid[0:192:stride, 0:256:stride]
    d = depth[::stride, ::stride].astype(np.float32) / 1000.
    valid = np.isfinite(d) & (d >= .2) & (d <= 5.) & (mask[::stride, ::stride] >= 128)
    # Pixel-centre scaling matches bilinear RGB-posterior resampling. Camera
    # distortion is inverted on rays, leaving source RGB/depth sampling aligned.
    uv = np.column_stack([
        ((u[valid] + .5) * camera['width'] / 256. - .5),
        ((v[valid] + .5) * camera['height'] / 192. - .5),
    ])
    normalized = cv2.undistortPoints(
        uv[:, None, :], camera['K'], camera['distortion'])[:, 0, :]
    local = np.column_stack([normalized, np.ones(len(uv))]) * d[valid, None]
    # COLMAP stores world-to-camera R,t; invert it for depth backprojection.
    points = ((local - pose['translation']) @ pose['rotation']).astype(np.float32)
    logits = np.log(np.clip(probability[valid], 1e-12, 1.)).astype(np.float32)
    imu = [sample['imu'] for sample in motion_samples]
    angular = [np.linalg.norm(s['rotate_rate']) for s in imu]
    # ARKit/Core Motion supplies gravity-separated user acceleration in g.
    acceleration = [np.linalg.norm(np.asarray(s['acceleration']) + s['gravity']) * 9.81
                    for s in imu]
    motion, angular_rms, acceleration_deviation = compute_motion_reliability(
        angular, acceleration, parameters['motion_angular_scale'],
        parameters['motion_accel_scale'], parameters['imu_gravity'],
        parameters['motion_min_reliability'])
    # return_length computes the same exact radius counts as runtime without
    # materializing the large RGB-D neighbour-index lists.
    density = cKDTree(local).query_ball_point(local, r=.3, return_length=True)
    _, _, semantic = compute_semantic_reliability(
        logits, profile.K, parameters['semantic_confidence_floor'])
    reliability = combine_reliability(
        motion, compute_density_reliability(density, parameters['density_scale']),
        compute_range_reliability(np.linalg.norm(local, axis=1), parameters['range_scale_m']),
        1., semantic)
    return {'points': points, 'logits': logits, 'reliability': reliability}, {
        'valid_points': len(points), 'motion_reliability': motion,
        'angular_rms_rad_s': angular_rms, 'acceleration_deviation_m_s2': acceleration_deviation,
        'mean_point_reliability': float(reliability.mean()),
    }, probability.argmax(2), valid


def make_plot(output, xyz, bits, canonical, predictions, results, frame_count):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    colors = np.vstack([np.array(open_profile('indoor7').colors) / 255., [0., 0., 0.]])
    valid = np.flatnonzero(bits > 0)
    shown = valid[::max(1, len(valid) // 22000)]
    fig = plt.figure(figsize=(15, 10))
    views = [('Reference (mapped annotation)', canonical),
             ('GA-BSVM', predictions['full']), ('Arithmetic mean', predictions['arithmetic'])]
    for panel, (title, label) in enumerate(views, 1):
        ax = fig.add_subplot(2, 2, panel, projection='3d')
        pts = xyz[shown]
        ax.scatter(*pts.T, c=colors[label[shown]], s=.5, rasterized=True)
        ax.view_init(elev=35, azim=-55)
        ax.set_box_aspect(np.maximum(np.ptp(xyz, axis=0), .1))
        ax.set_title(title)
        ax.set_xlabel('x / m'); ax.set_ylabel('y / m'); ax.set_zlabel('z / m')
    ax = fig.add_subplot(2, 2, 4)
    x = np.arange(len(METHODS))
    ax.bar(x - .18, [100 * results[m]['mIoU_known7_all'] for m in METHODS], .36, label='Known-7 mIoU')
    ax.bar(x + .18, [100 * results[m]['accuracy_8_all'] for m in METHODS], .36, label='8-class accuracy')
    ax.set_xticks(x, ['GA-BSVM', 'Vote', 'Mean', 'Quality mean', 'RBU', 'Geom. mean'], rotation=25)
    ax.set_ylabel('% (fixed full mesh domain)'); ax.set_ylim(0, 100); ax.legend()
    fig.suptitle(f'ScanNet++ 06b5863f73 | {frame_count} fixed frames | 0.1 m voxels')
    fig.legend(handles=[Patch(facecolor=color, label=name) for color, name in
                        zip(colors, (*EVAL_CLASSES, 'unobserved'))],
               loc='lower center', ncol=9, fontsize=9, frameon=False)
    fig.tight_layout(rect=(0, .035, 1, .97))
    fig.savefig(output / 'comparison.png', dpi=150)
    plt.close(fig)


def write_report(output, protocol, results, reference, frame_rows):
    lines = [
        '# ScanNet++ 单场景最小融合对比', '',
        f"完成日期：{datetime.now(ZoneInfo('Asia/Taipei')).strftime('%Y-%m-%d %H:%M:%S %Z')}。",
        '', '## 目的与实际范围', '',
        f"场景 `{protocol['scene_id']}`，官方训练集单个卧室；固定 {len(protocol['selected_frame_ids'])} 帧，",
        f"按已注册相机的原始时间戳均匀抽样，覆盖 {protocol['duration_sec']:.2f} 秒。",
        '未训练、未调参；现有 ADE20K-B0、indoor7 类别投影及 VoxelMap 保持不变。',
        'RGB-D 与给定 COLMAP 位姿代替 Gazebo LiDAR/FAST-LIO 输入；本结果评价离线融合层。',
        '', '## 主要结果', '',
        '| 方法 | 七类 mIoU（全域） | 八类准确率（全域） | 七类准确率（全域） | 已覆盖处八类准确率 | 覆盖率 |',
        '|---|---:|---:|---:|---:|---:|',
    ]
    for method in METHODS:
        r = results[method]
        lines.append(f"| {NAMES[method]} | {r['mIoU_known7_all']*100:.3f}% | {r['accuracy_8_all']*100:.3f}% | "
                     f"{r['accuracy_known7_all']*100:.3f}% | {r['accuracy_8_covered']*100:.3f}% | {r['coverage']*100:.3f}% |")
    lines += ['', '| 类别 IoU（全域） | ' + ' | '.join(NAMES[m] for m in METHODS) + ' |',
              '|---|' + '---:|' * len(METHODS)]
    for c, name in enumerate(EVAL_CLASSES):
        values = [results[m]['per_class_IoU'][c] for m in METHODS]
        lines.append('| ' + name + ' | ' + ' | '.join('未定义' if v is None else f'{v*100:.3f}%' for v in values) + ' |')
    delta = (results['full']['mIoU_known7_all'] - results['arithmetic']['mIoU_known7_all']) * 100
    delta_acc = (results['full']['accuracy_8_all'] - results['arithmetic']['accuracy_8_all']) * 100
    lines += ['', f'完整方法相对算术平均：七类 mIoU {delta:+.3f} 个百分点，八类准确率 {delta_acc:+.3f} 个百分点。',
              '本次总体准确率略升，但主要分割指标 mIoU 没有超过算术平均，不能表述为分割性能全面领先。',
              'door/table 的 IoU 为 0，shelf 也很低；详细数值如上，不按低分删去这些类别。',
              '这是单个训练集场景的探索结果；不能据此推断跨场景优势或达到官方排行榜水平。',
              '', '## 评价口径', '',
              f"几何网格 {reference['mesh_vertices']:,} 个顶点；有效标注 {reference['annotated_vertices']:,} 个；",
              f"未标注/匿名排除 {reference['ignored_vertices']:,} 个；投影后多标签位置 {reference['multilabel_vertices']:,} 个。",
              '使用 segments.json 和全部 segments_anno.json 标注组构造可接受类别集合；Top-1 命中任一标签即正确，',
              '否则按首个标注类别计入混淆。既有语义可视化 PLY 的单一 label 没有替代多标签真值。',
              '', '七类为 floor/wall/door/chair/table/shelf/bed；desk、study table 合并为 table，bookcase 合并为 shelf。',
              '其余有标注物体映射为 other，与模型原有 unknown background 通道对应；',
              'other 也参与混淆，因此误把其它物体报成桌椅会贡献相应 FP。七类 mIoU 为主要分割指标，',
              '八类总体准确率及每类 IoU 同时给出。各方法使用当前共同类别投影（包含 ADE20K desk→table）；映射收益不能归为融合收益。',
              '', '固定域为整个有效标注网格。按与运行体素一致的 float32 坐标及 floor(x/0.1) 查询；',
              '没有对应体素的顶点记为未观测，计入全域 FN，不做最近邻补洞。覆盖处指标仅作补充。',
              '按网格顶点计权，不是表面积计权，也不是官方 top100 成绩。无独立二维像素真值，未把三维指标冒充二维分割精度。',
              '', '## 实际配置与公平性', '',
              '手机原始 256×192 深度按步长 2 采样，保留 0.2–5 m 且匿名掩码有效的点；',
              'RGB 输入保持原始分辨率，模型原生后验先汇总到八通道，再双线性采样到深度网格。',
              'COLMAP OPENCV 内参/畸变与扫描对齐位姿用于反投影；深度不是由标注网格渲染。',
              'IMU 在 ±0.15 s 窗口取 RMS；手机 user acceleration 与 gravity 相加并乘 9.81，适配现有运动权重。',
              '密度半径 0.3 m、密度尺度 8、量程尺度 20 m、语义最低权重 0.15；视野因子按原配置为 1。',
              '体素 0.1 m，先验 1，帧支持上限 3，总 alpha 上限 200，无时间衰减/TTL；源去重与 0.1 s 时间支持沿用运行代码。',
              '不按语义类别或真值删几何；未使用标注作为预测输入。每种方法使用相同源接纳、体素和质量加权帧后验。',
              '经典方法是相同输入上的融合规则，不是完整复现外部论文的建图系统。',
              '', f"全部帧输入点数 {sum(r['valid_points'] for r in frame_rows):,}，最终体素数 {protocol['final_voxels']:,}。",
              'frame_metrics.csv 的深度点到扫描顶点距离仅检查几何对齐，没有据此筛点或选帧。',
              '', '执行记录：首次启动因本机没有 ffmpeg 可执行文件而在处理任何观测前结束；',
              '改用已安装 OpenCV 按原始帧号精确读取后，完成一次 64 帧对比。两次启动记录均保留在 run.log。',
              '', '## 输出与复现', '',
              '- comparison.png：参考类别、完整方法、算术平均三维预览及主指标。',
              '- final_metrics.csv / by_class_metrics.csv / confusion_matrices.json：主表、各类 IoU 和完整混淆。',
              '- predictions.npz / voxel_probabilities.npz：逐网格顶点输出及最终体素概率。',
              '- observations/：固定帧的 points/reliability/logits/source 时间；重放不需要重新推理。',
              '- frame_metrics.csv / input_previews/：实际处理帧、运动/几何量与四帧前端预览。',
              '- config/protocol.json：输入、固定抽帧、映射、模型版本、参数与解释；config/ 保留本次源码。',
              '', '在当前项目 Python 环境中运行（不启动 ROS）：', '', '```bash',
              'cd /home/yk/ws/src/semantic_mapping',
              'HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 MPLCONFIGDIR=/tmp/semantic_scannetpp_mpl \\',
              'python3 -m semantic_mapping.offline.compare_scannetpp_fusion \\',
              f"  --dataset {protocol['dataset']} --scene {protocol['scene_id']} " + chr(92),
              f"  --frames {len(protocol['selected_frame_ids'])} --depth-stride 2 --output /tmp/scannetpp_new_result",
              '```', '', '仅运行本批 64 帧比较及与新增数据适配/指标相关的最小检查；没有启动仿真、导航、硬件或其它实验。',
              '', '## 一手格式依据', '',
              *[f'- [{name}]({url})' for name, url in SOURCES.items()], '']
    (output / 'README.md').write_text('\n'.join(lines), encoding='utf-8')


def run(args):
    started = time.monotonic()
    root, output = args.dataset.resolve(), args.output.resolve()
    scene = root / 'data' / args.scene
    output.mkdir(parents=True, exist_ok=True)
    for directory in ('config', 'observations', 'input_previews'):
        (output / directory).mkdir(exist_ok=True)
    repo = Path(__file__).resolve().parents[2]
    if (output / 'summary.json').exists():
        raise ValueError('Output already has completed results; use a new directory')
    write_json(output / 'run_status.json', {'status': 'running'})
    parameters = yaml.safe_load((repo / 'config/semantic_mapping_sim_indoor.yaml').read_text())['ga_bsvm_node']['ros__parameters']
    poses = json.loads((scene / 'iphone/pose_intrinsic_imu.json').read_text())
    frames = read_cameras(scene / 'iphone')
    selected = select_frames(frames, poses, args.frames)
    model_id = Path(args.model).expanduser().resolve()
    protocol = {
        'dataset': str(root), 'scene_id': args.scene,
        'scene_split': 'nvs_sem_train' if args.scene in (root / 'splits/nvs_sem_train.txt').read_text().splitlines() else 'other',
        'selected_frame_ids': selected, 'registered_frames': len(frames),
        'sampling': 'nearest registered frame to uniformly spaced timestamps; fixed before scores',
        'depth_stride': args.depth_stride, 'depth_range_m': [.2, 5.],
        'model': str(model_id), 'model_identifier': 'nvidia/segformer-b0-finetuned-ade-512-512',
        'posterior_temperature': 1., 'profile': 'indoor7',
        'gt_known_aliases': GT_ALIASES, 'eval_classes': EVAL_CLASSES,
        'sources': SOURCES, 'parameters': parameters,
        'reference_domain': 'all annotated non-anonymous original mesh vertices',
        'multilabel': 'any top1 hit; first annotation on mismatch',
        'query': 'exact float32 0.1 m voxel; absent is unobserved FN',
        'input_geometry': 'measured iphone depth, scan-aligned COLMAP OPENCV poses/distortion',
    }
    old_protocol_path = output / 'config/protocol.json'
    if old_protocol_path.exists():
        old = json.loads(old_protocol_path.read_text())
        for name in ('selected_frame_ids', 'model', 'depth_stride', 'parameters', 'gt_known_aliases'):
            if old[name] != json.loads(json.dumps(protocol[name])):
                raise ValueError('Cannot reuse observations under a changed protocol: ' + name)
    protocol['duration_sec'] = float(poses[f'frame_{selected[-1]:06d}']['timestamp'] - poses[f'frame_{selected[0]:06d}']['timestamp'])
    write_json(old_protocol_path, protocol)
    for source in (Path(__file__), repo / 'semantic_mapping/runtime/voxel_map.py',
                   repo / 'semantic_mapping/runtime/reliability_factors.py',
                   repo / 'semantic_mapping/runtime/semantic_profile.py',
                   repo / 'semantic_mapping/offline/compare_classical_fusion.py',
                   repo / 'config/semantic_mapping_sim_indoor.yaml'):
        shutil.copy2(source, output / 'config' / source.name)
    checkpoint = json.loads((model_id / 'config.json').read_text())
    profile = open_profile('indoor7', {int(k): v for k, v in checkpoint['id2label'].items()})
    protocol['checkpoint_label_lookup'] = {str(k): EVAL_CLASSES[v] for k, v in enumerate(profile.raw_lookup)}
    xyz, rgb_mesh, bits, canonical, mapping = reference_labels(scene)
    protocol['dataset_raw_label_mapping'] = mapping
    reference = {
        'mesh_vertices': len(xyz), 'annotated_vertices': int(np.sum(bits > 0)),
        'ignored_vertices': int(np.sum(bits == 0)),
        'multilabel_vertices': int(np.sum((bits > 0) & ((bits & (bits - 1)) != 0))),
        'acceptable_reference_per_class': {c: int(np.sum((bits & (1 << i)) != 0))
                                           for i, c in enumerate(EVAL_CLASSES)},
    }
    write_json(output / 'reference.json', reference)
    write_json(old_protocol_path, protocol)
    mesh_tree = cKDTree(xyz)
    vm = VoxelMap(**{k: parameters[k] for k in (
        'voxel_size', 'evidence_prior', 'evidence_strength', 'evidence_decay',
        'evidence_decay_reference_sec', 'max_frame_evidence', 'max_total_evidence',
        'source_history_size', 'uncertainty_entropy_weight')}, K=profile.K)
    # Dynamic capacity here is array bookkeeping only; geometry comes from vm.
    pool = ClassicalPool(100000, profile.K)
    voxel_index, frame_rows = {}, []
    uncached = [i for i in selected if not (output / 'observations' / f'frame_{i:06d}.npz').exists()]
    model_parts = rgb_process = mask_process = None
    if uncached:
        import torch
        torch.set_num_threads(args.cpu_threads)
        model_parts = _load_model(str(model_id), 'cpu', False)
        protocol['runtime'] = {'torch': torch.__version__, 'cpu_threads': args.cpu_threads, 'device': 'cpu'}
        depths, depth_count = read_depth_frames(scene / 'iphone/depth.bin', uncached)
        if depth_count != len(poses):
            raise ValueError('Depth and pose sequence lengths disagree')
        camera = frames[selected[0]]['camera']
        rgb_process = decode_video(scene / 'iphone/rgb.mkv', uncached, camera['width'], camera['height'])
        mask_process = decode_video(scene / 'iphone/rgb_mask.mkv', uncached, 256, 192, gray=True)
    ordered_poses = sorted(poses.values(), key=lambda p: p['timestamp'])
    stamps = np.array([p['timestamp'] for p in ordered_poses])
    preview_frames = set(np.array(selected)[np.linspace(0, len(selected) - 1, 4, dtype=int)])
    try:
        for number, frame_id in enumerate(selected, 1):
            cache = output / 'observations' / f'frame_{frame_id:06d}.npz'
            pose_info = poses[f'frame_{frame_id:06d}']
            timestamp = float(pose_info['timestamp'])
            if cache.exists():
                with np.load(cache, allow_pickle=False) as a:
                    observation = {k: a[k] for k in ('points', 'logits', 'reliability')}
                    row = json.loads(str(a['frame_metrics']))
            else:
                camera = frames[frame_id]['camera']
                rgb = read_video_frame(rgb_process, camera['width'], camera['height'])
                mask = read_video_frame(mask_process, 256, 192, gray=True)
                nearby = [ordered_poses[i] for i in np.flatnonzero(np.abs(stamps - timestamp) <= parameters['imu_window_sec'])]
                observation, row, front_mask, valid = make_observation(
                    rgb, mask, depths[frame_id], camera, frames[frame_id], nearby,
                    model_parts, profile, parameters, args.depth_stride)
                distances = mesh_tree.query(observation['points'][::max(1, len(observation['points']) // 512)])[0]
                row.update({'frame_id': frame_id, 'timestamp_sec': timestamp,
                            'geometry_median_m': float(np.median(distances)),
                            'geometry_p90_m': float(np.quantile(distances, .9))})
                # Detect wrong coordinate conventions before interpreting scores.
                if row['geometry_median_m'] > .2:
                    raise ValueError(f'Frame {frame_id} median geometry mismatch exceeds 0.2 m')
                np.savez_compressed(cache, **observation, timestamp_sec=timestamp,
                                    source_ns=int(round(timestamp * 1e9)), frame_metrics=json.dumps(row))
                if frame_id in preview_frames:
                    small = cv2.resize(rgb, (256, 192))
                    color = np.asarray(profile.colors)[front_mask]
                    overlay = (small[::args.depth_stride, ::args.depth_stride].astype(float) * .5 + color * .5).astype(np.uint8)
                    overlay[~valid] = 0
                    Image.fromarray(overlay).resize((512, 384)).save(output / 'input_previews' / f'frame_{frame_id:06d}.png')
            vm.update(**observation, timestamp_sec=timestamp,
                      source_id=('scannetpp_iphone', int(round(timestamp * 1e9))))
            points = observation['points']
            keys, inverse = np.unique(np.floor(points / vm.voxel_size).astype(int), axis=0, return_inverse=True)
            quality = np.bincount(inverse, weights=observation['reliability']) / np.bincount(inverse)
            quality_by_key = {tuple(k): q for k, q in zip(keys, quality)}
            for key, (_, probability) in vm.last_effective_updates.items():
                if key not in voxel_index:
                    voxel_index[key] = len(voxel_index)
                if voxel_index[key] >= len(pool.count):
                    raise ValueError('This minimal-scene adapter exceeded 100,000 voxels')
                pool.observe(voxel_index[key], probability, quality_by_key[key])
            frame_rows.append(row)
            write_rows(output / 'frame_metrics.csv', frame_rows)
            write_json(output / 'run_status.json', {'status': 'running', 'frames': number, 'target_frames': len(selected)})
            print(f'{number}/{len(selected)} frame={frame_id} points={len(points)} voxels={len(vm.voxels)} geometry_median={row["geometry_median_m"]:.3f}m elapsed={time.monotonic()-started:.1f}s', flush=True)
    finally:
        for process in (rgb_process, mask_process):
            if process is not None:
                process['capture'].release()
    if set(voxel_index) != set(vm.voxels):
        raise ValueError('Methods have different geometric coverage')
    size = len(voxel_index)
    keys = list(voxel_index)
    p = {'full': np.array([vm.get_probabilities(k) for k in keys])}
    p.update({m: pool.probabilities(m)[:size] for m in METHODS[1:]})
    if not all(np.isfinite(v).all() and np.allclose(v.sum(1), 1., atol=1e-6) for v in p.values()):
        raise ValueError('Invalid final probability distributions')
    query = np.floor(xyz / vm.voxel_size).astype(int)
    lookup = np.fromiter((voxel_index.get(tuple(k), -1) for k in query), dtype=np.int64)
    covered = lookup >= 0
    predictions, results, metrics_rows, class_rows = {}, {}, [], []
    for method in METHODS:
        pred = np.full(len(xyz), UNOBSERVED, dtype=np.uint8)
        pred[covered] = p[method].argmax(1)[lookup[covered]]
        predictions[method] = pred
        result = segmentation_metrics(pred, bits, canonical)
        results[method] = result
        metrics_rows.append({'method': method, **{k: v for k, v in result.items() if k not in ('per_class_IoU', 'confusion')}})
        for c, name in enumerate(EVAL_CLASSES):
            class_rows.append({'method': method, 'class': name, 'IoU_all': result['per_class_IoU'][c],
                               'acceptable_reference_vertices': reference['acceptable_reference_per_class'][name]})
    protocol['final_voxels'] = size
    write_json(old_protocol_path, protocol)
    write_rows(output / 'final_metrics.csv', metrics_rows)
    write_rows(output / 'by_class_metrics.csv', class_rows)
    write_json(output / 'confusion_matrices.json', {'rows': EVAL_CLASSES, 'columns': [*EVAL_CLASSES, 'unobserved'],
                                                   'methods': {m: results[m]['confusion'] for m in METHODS}})
    np.savez_compressed(output / 'predictions.npz', xyz=xyz, rgb=rgb_mesh, label_bits=bits,
                        canonical=canonical, covered=covered, **predictions)
    np.savez_compressed(output / 'voxel_probabilities.npz', voxel_keys=np.array(keys),
                        alpha=np.array([vm.voxels[k]['alpha'] for k in keys]),
                        source_counts=pool.count[:size], **p)
    make_plot(output, xyz, bits, canonical, predictions, results, len(selected))
    write_report(output, protocol, results, reference, frame_rows)
    write_json(output / 'summary.json', {'reference': reference, 'methods': results,
                                        'frames': len(selected), 'elapsed_sec': time.monotonic() - started})
    write_json(output / 'run_status.json', {'status': 'completed', 'frames': len(selected)})
    print(json.dumps(metrics_rows, ensure_ascii=False, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=Path('/home/yk/ws/datasets/scannetpp'))
    parser.add_argument('--scene', default='06b5863f73')
    parser.add_argument('--frames', type=int, default=64)
    parser.add_argument('--depth-stride', type=int, default=2)
    parser.add_argument('--cpu-threads', type=int, default=8)
    parser.add_argument('--model', default='/home/yk/.cache/huggingface/hub/models--nvidia--segformer-b0-finetuned-ade-512-512/snapshots/489d5cd81a0b59fab9b7ea758d3548ebe99677da')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.frames < 2 or args.depth_stride < 1:
        parser.error('frames must be >= 2 and depth-stride must be >= 1')
    run(args)


if __name__ == '__main__':
    main()

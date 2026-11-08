"""Read cached schemas and source/config boundaries; no inference or map replay."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

WS = Path('/home/yk/ws')
REPO = WS / 'src/semantic_mapping'
SCAN = WS / 'indoor_benchmark_runs/scannetpp'
GAZ = WS / 'indoor_benchmark_runs/aws_small_house'


def inspect_npz(path, probability_fields=()):
    with np.load(path, allow_pickle=False) as z:
        result = {'path': str(path), 'arrays': {
            k: {'shape': list(z[k].shape), 'dtype': str(z[k].dtype)} for k in z.files}}
        result['probability_checks'] = {}
        for name in probability_fields:
            a = z[name]
            good = bool(a.ndim == 2 and a.shape[1] == 8 and np.isfinite(a).all()
                        and (a >= 0).all() and np.allclose(a.sum(1), 1, atol=1e-6, rtol=0))
            result['probability_checks'][name] = good
            if not good:
                raise ValueError(f'Invalid cached posterior: {path}:{name}')
        return result


def run():
    office = SCAN / '20261105_独立办公室1ada7a0617冻结四方法验证'
    bedroom = SCAN / '20261105_算法冻结与独立验证审计/development_archive'
    baseline = GAZ / '20261103_当前映射基线与精确归因'
    evidence = GAZ / '20261104_冻结地图目标决策'
    protocol = json.loads((office / 'config/protocol.json').read_text())
    result = {'date': '2026-11-08', 'timezone': 'Asia/Taipei',
              'scope': 'Read-only cache/schema and code-boundary checks, not experiment results',
              'git_head': subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO, text=True).strip(),
              'worktree_at_preflight': subprocess.check_output(['git', 'status', '--short', '--branch'], cwd=REPO, text=True),
              'scenes_in_checked_root': sorted(p.name for p in (WS / 'datasets/scannetpp/data').iterdir() if p.is_dir()),
              'scene_assets': {}, 'caches': [], 'frame_caches': [], 'frozen_sources': {}}
    for scene in ('06b5863f73', '1ada7a0617', '3864514494'):
        base = WS / 'datasets/scannetpp/data' / scene
        result['scene_assets'][scene] = {r: (base / r).is_file() for r in protocol['required_scene_files']}
    for base in (bedroom, office / 'four_arm'):
        result['caches'].append(inspect_npz(base / 'four_arm_probabilities.npz', ('B0', 'B1', 'B2', 'B3')))
    result['caches'].append(inspect_npz(baseline / 'prediction_only_maps.npz', ('mean', 'full', 'matched_mean')))
    result['caches'].append(inspect_npz(evidence / 'map_evidence.npz'))
    result['caches'].append(inspect_npz(GAZ / '20261103_厨房最小独立语义评价/truth/local_visual_mesh.npz'))
    for base in (SCAN / '20261102_质量视角几何改进/shared_input', office / 'shared_cache'):
        config = json.loads((base / 'config/protocol.json').read_text())
        frames = config['selected_frame_ids']
        missing = [i for i in frames if not (base / 'observations' / f'frame_{i:06d}.npz').is_file()]
        if missing or len(frames) != 64:
            raise ValueError(f'Incomplete selected cache: {base}: {missing}')
        result['frame_caches'].append({'path': str(base), 'selected_frames': len(frames),
            'missing_selected_frames': missing,
            'one_schema_sample_only': inspect_npz(base / 'observations' / f'frame_{frames[0]:06d}.npz')})
    with np.load(baseline / 'prediction_only_maps.npz') as a, np.load(evidence / 'map_evidence.npz') as b:
        result['gazebo_shared_map'] = {'keys_identical': bool(np.array_equal(a['keys'], b['keys'])),
                                      'alpha_identical': bool(np.array_equal(a['alpha'], b['alpha']))}
        if not all(result['gazebo_shared_map'].values()):
            raise ValueError('Gazebo cached map identity mismatch')
    for relative in protocol['source_files']:
        frozen = office / 'config/frozen_source' / relative
        current = REPO / relative
        result['frozen_sources'][relative] = bool(frozen.is_file() and current.read_bytes() == frozen.read_bytes())
    if not all(result['frozen_sources'].values()):
        raise ValueError('Current production source differs from the frozen office source')
    sys.path.insert(0, str(REPO))
    from semantic_mapping.runtime.semantic_profile import open_profile
    model_labels = json.loads((Path(protocol['checkpoint']) / 'config.json').read_text())['id2label']
    profile = open_profile('indoor7', checkpoint_labels=model_labels)
    result['query_acceptance'] = {q: bool(profile.resolve_query(q).accepted)
        for q in ('floor', 'wall', 'door', 'chair', 'table', 'shelf', 'bed', 'other')}
    nav = (REPO / 'config/nav2_sim_params.yaml').read_text()
    node = (REPO / 'semantic_mapping/runtime/ga_bsvm_node.py').read_text()
    training = (REPO / 'semantic_mapping/offline/segformer_training.py').read_text()
    result['static_blockers'] = {
        'nav_allow_unknown_true': 'allow_unknown: true' in nav,
        'controller_collision_detection_false': 'use_collision_detection: false' in nav,
        'semantic_goal_and_robot_zeroing_present': 'cost_data[ny * width + nx] = 0' in node,
        'training_electric_bicycle_binding_present': "project_classes.index('electric_bicycle')" in training,
        'full_navigation_safety_accepted': False,
        'E2_E3_ready': False,
    }
    sf = SCAN / '20261103_SemanticFusion统一前端对比'
    result['semanticfusion_adapted_artifacts'] = {str(p): p.is_file() for p in (
        Path('/home/yk/SemanticFusion/build-matched/SemanticFusionMatched'),
        Path('/home/yk/SemanticFusion/benchmark/run_map.sh'), sf / 'metrics.csv', sf / 'summary.json')}
    result['historical_26_components'] = json.loads((GAZ / '20261104_26邻接候选与同侧几何核查/results.json').read_text())['counts']
    result['historical_goal_approach_audit'] = json.loads((evidence / 'implementation_audit.json').read_text())['approach_dry_run']
    result['validation_status'] = 'PASS_CACHE_PREFLIGHT_ONLY'
    result['not_performed'] = ['training', 'download', 'frontend inference', 'fusion/map replay',
                               'Gazebo/ROS startup', 'goal publication', 'robot motion', 'Nav2 acceptance']
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = run()
    with args.output.open('x') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({k: result[k] for k in ('validation_status', 'scenes_in_checked_root',
                                           'gazebo_shared_map', 'query_acceptance', 'static_blockers')}, ensure_ascii=False, indent=2))

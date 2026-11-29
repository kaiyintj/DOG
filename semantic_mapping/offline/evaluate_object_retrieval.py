"""Offline object-goal retrieval on frozen ScanNet++ four-arm map caches.

``predict`` builds every arm's ranked query clusters from map probabilities and
shared source-admission metadata only (GT scene files are blocked by an audit
hook). ``score`` then loads ScanNet++ instance annotations and evaluates the
saved candidates. ``aggregate`` pools per-scene metrics with a scene-level
bootstrap. Approach points need a robot body and floor height, so they are not
evaluated on handheld ScanNet++ captures (LAR/PSR/NSR/SPL = N/A).
"""

import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

from semantic_mapping.runtime.object_hypothesis import HypothesisOptions, rank_object_hypotheses
from semantic_mapping.offline.retrieval_clusters import QueryClusterPolicy, rank_query_clusters
from semantic_mapping.offline.scannetpp_geometry import read_cameras, read_vertices


QUERIES = {'chair': 3, 'table': 4, 'shelf': 5, 'bed': 6}
VOXEL = 0.1
# Protocol section 7 surface tolerance for 0.1 m voxels.
HIT_XY_M = 0.07071
HIT_3D_M = 0.08660
MIX_MIN_VOXELS = 3
OBSERVED_MIN_VOXELS = 3
STRUCTURAL = ('wall', 'floor', 'ceiling', 'REMOVE', 'remove', 'split')
# Object-level ScanNet++ instance labels per query, fixed from metadata before scoring.
# Labels containing a query keyword but not listed are AMBIGUOUS: never TP or FP.
RETRIEVAL_ALIASES = {
    'chair': (
        'chair', 'chairs', 'office chair', 'arm chair', 'armchair', 'dining chair',
        'sofa chair', 'lounge chair', 'office visitor chair', 'rolling chair',
        'folding chair', 'desk chair', 'gaming chair', 'gamer chair', 'wheeled chair',
        'swivel chair', 'high chair', 'baby chair', 'barber chair', 'piano chair',
        'round chair', 'relaxing chair', 'deck chair', 'ottoman chair', 'papasan chair',
        'bean bag chair', 'hanging chair', 'roman chair', 'stack of chairs',
        'stacked chairs',
    ),
    'table': (
        'table', 'tables', 'desk', 'office table', 'office desk', 'coffee table',
        'classroom table', 'conference table', 'computer desk', 'computer table',
        'dining table', 'dinner table', 'high table', 'side table', 'sidetable',
        'end table', 'center table', 'study table', 'round table', 'tall table',
        'short table', 'folding table', 'folding desk', 'laptop table', 'bar table',
        'glass table', 'wheeled side table', 'rolling table', 'tv table',
        'wall mounted table', 'decorative table',
    ),
    'shelf': (
        'shelf', 'shelves', 'shelve', 'bookshelf', 'book shelf', 'bookcase',
        'storage shelf', 'kitchen shelf', 'garage shelf', 'wall shelf',
        'wall shelf unit', 'shelving unit', 'built-in shelf', 'low bookshelf',
        'small bookshelf', 'rack shelf', 'cube shelves', 'cube shelve', 'mini shelf',
        'glass shelf', 'hanging shelf', 'entryway shelf', 'rolling shelf',
    ),
    'bed': (
        'bed', 'loft bed', 'bunkbed', 'canopy bed', 'murphy bed', 'folding bed',
        'camping bed', 'bed frame',
    ),
}
KEYWORDS = {
    'chair': ('chair', 'chairs', 'armchair'),
    'table': ('table', 'tables', 'desk', 'desks', 'sidetable'),
    'shelf': ('shelf', 'shelves', 'shelve', 'shelving', 'bookshelf', 'bookshelves',
              'bookcase', 'bookcases'),
    'bed': ('bed', 'beds', 'bunkbed', 'bedframe'),
}
GT_SCENE_FILES = ('segments_anno.json', 'segments.json', 'mesh_aligned', 'pc_aligned')


def retrieval_class(label):
    """Return (query, 'positive'|'ambiguous') or (None, None) for one raw label."""
    label = label.strip().lower()
    for query, names in RETRIEVAL_ALIASES.items():
        if label in names:
            return query, 'positive'
    tokens = set(label.replace('-', ' ').replace('/', ' ').split())
    for query, words in KEYWORDS.items():
        if tokens & set(words):
            return query, 'ambiguous'
    return None, None


def plain(x):
    if isinstance(x, dict):
        return {str(k): plain(v) for k, v in x.items()}
    if isinstance(x, (tuple, list)):
        return [plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, np.generic):
        return x.item()
    return x


def write_csv(path, rows):
    if not rows:
        path.write_text('')
        return
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: json.dumps(plain(v)) if isinstance(v, (dict, list, tuple))
                             else plain(v) for k, v in row.items()})


def evidence_probabilities(alpha, prior):
    """Production ``get_evidence_probabilities`` for an alpha array."""
    evidence = np.maximum(np.asarray(alpha, dtype=np.float64) - prior, 0.0)
    total = evidence.sum(1, keepdims=True)
    uniform = np.full_like(evidence, 1.0 / evidence.shape[1])
    return np.where(total > 1e-12, evidence / np.maximum(total, 1e-12), uniform)


def query_arm(probability, weight_sum, positions, keys, class_id, params, robot, options=None):
    """Shared admission + production (or P2 ``options``) clustering for one query."""
    admitted = (
        (weight_sum >= params['query_min_weight_sum'])
        & (probability[:, class_id] >= params['query_min_class_prob'])
    )
    if params['query_require_class_argmax']:
        admitted &= probability.argmax(1) == class_id
    voxels = [{
        'key': tuple(int(v) for v in keys[i]), 'pos': positions[i],
        'score': float(probability[i, class_id]), 'similarity': 0.0,
        'class_probability': float(probability[i, class_id]),
        'evidence': float(weight_sum[i]), 'uncertainty': 1.0,
    } for i in np.flatnonzero(admitted)]
    policy = QueryClusterPolicy(**{
        k: params[k] for k in QueryClusterPolicy.__dataclass_fields__ if k in params})
    if options is None:
        ranked, diagnostics = rank_query_clusters(
            voxels, policy, robot_position=robot, query_class_idx=class_id)
    else:
        ranked, diagnostics = rank_object_hypotheses(
            voxels, policy, robot_position=robot, query_class_idx=class_id, options=options)
    return int(admitted.sum()), ranked, diagnostics


def load_inputs(args):
    with np.load(args.four_arm, allow_pickle=False) as z:
        keys = z['voxel_keys']
        arms = {'E0': z['B0'], 'RBU': z['B1']}
    with np.load(args.alpha, allow_pickle=False) as z:
        np.testing.assert_array_equal(z['voxel_keys'], keys)
        alpha = z['alpha']
    with np.load(args.events, allow_pickle=False) as z:
        ids, budget, event_keys = z['ids'], z['budget'], z['keys']
    if ids.min() < 0 or ids.max() >= len(keys):
        raise ValueError('Event voxel ids do not index the four-arm keys')
    if not np.array_equal(event_keys, keys[ids]):
        raise ValueError('Source-event voxel keys do not match the four-arm map')
    protocol = json.loads((args.source_run / 'config/protocol.json').read_text())
    if protocol['scene_id'] != args.scene:
        raise ValueError('Source run belongs to another scene')
    params = dict(protocol['parameters'])
    params.update(json.loads(args.query_parameters.read_text()) if args.query_parameters else {})
    arms['E1'] = evidence_probabilities(alpha, params['evidence_prior'])
    weight_sum = np.bincount(ids, weights=budget, minlength=len(keys))
    positions = (keys.astype(np.float32) + 0.5) * np.float32(VOXEL)
    return keys, arms, weight_sum, positions, params, protocol


def camera_center(dataset, scene, frame_id):
    frame = read_cameras(dataset / 'data' / scene / 'iphone')[frame_id]
    return (-frame['rotation'].T @ frame['translation']).astype(np.float32)


def predict(args):
    out = args.output
    out.mkdir(parents=True, exist_ok=False)

    def audit(event, audit_args):
        if event == 'open' and isinstance(audit_args[0], (str, bytes)):
            name = str(audit_args[0])
            if '/scans/' in name and any(f in name for f in GT_SCENE_FILES):
                raise RuntimeError('GT access during prediction: ' + name)
    sys.addaudithook(audit)
    keys, arms, weight_sum, positions, params, protocol = load_inputs(args)
    robot = camera_center(args.dataset, args.scene, protocol['selected_frame_ids'][-1])
    options = None
    if args.hypothesis_options:
        options = HypothesisOptions(**json.loads(args.hypothesis_options.read_text()))
    candidates, decisions = [], []
    for arm in ('E0', 'E1', 'RBU'):
        for query, class_id in QUERIES.items():
            admitted, ranked, diagnostics = query_arm(
                arms[arm], weight_sum, positions, keys, class_id, params, robot, options)
            decisions.append({'scene': args.scene, 'arm': arm, 'query': query,
                              'admitted_voxels': admitted, 'candidate_count': len(ranked),
                              'cluster_diagnostics': diagnostics})
            for rank, c in enumerate(ranked, start=1):
                candidates.append({
                    'scene': args.scene, 'arm': arm, 'query': query, 'rank': rank,
                    'pos': c['pos'], 'score': c['score'], 'utility': c['utility'],
                    'evidence': c['evidence'], 'voxel_count': c['voxel_count'],
                    'voxel_keys': c['voxel_keys'],
                })
    prediction = {
        'scene': args.scene, 'robot_proxy': robot,
        'hypothesis_options': None if options is None else options.__dict__, 'robot_proxy_rule':
            'camera centre of the last selected source frame (prediction-only)',
        'map_voxels': len(keys), 'parameters': params, 'queries': QUERIES,
        'readout': 'E0 arithmetic; E1 production evidence probabilities; RBU own product',
        'admission_metadata': 'shared weight_sum = sum of admitted source-voxel budgets',
        'candidates': candidates, 'decisions': decisions, 'GT_used_for_prediction': False,
    }
    (out / 'prediction_only.json').write_text(json.dumps(plain(prediction), indent=1) + '\n')
    write_csv(out / 'decisions.csv', decisions)
    print(json.dumps(plain([{k: d[k] for k in ('arm', 'query', 'admitted_voxels',
                                               'candidate_count')} for d in decisions])))


def gt_instances(scene_dir):
    mesh = read_vertices(scene_dir / 'scans/mesh_aligned_0.05.ply')
    xyz = np.column_stack([mesh[n] for n in ('x', 'y', 'z')]).astype(np.float64)
    segments = np.asarray(
        json.loads((scene_dir / 'scans/segments.json').read_text())['segIndices'])
    groups = json.loads((scene_dir / 'scans/segments_anno.json').read_text())['segGroups']
    keep = np.ones(len(xyz), dtype=bool)
    mask_path = scene_dir / 'scans/mesh_aligned_0.05_mask.txt'
    if mask_path.stat().st_size:
        keep[np.atleast_1d(np.loadtxt(mask_path, dtype=int))] = False
    instances = []
    for group in groups:
        vertices = np.flatnonzero(np.isin(segments, group['segments']) & keep)
        if not len(vertices):
            continue
        query, role = retrieval_class(group['label'])
        points = xyz[vertices]
        instances.append({
            'instance_id': int(group['objectId']), 'label': group['label'].strip(),
            'query': query, 'role': role, 'points': points,
            'keys': {tuple(k) for k in np.floor(points / VOXEL).astype(int).tolist()},
            'structural': group['label'].strip().lower() in STRUCTURAL,
        })
    return instances


def _surface_match(tree_bundle, pos):
    """Measure one instance; both surface tolerances must hold for that instance."""
    tree3, tree2, owner = tree_bundle
    d3, i3 = tree3.query(pos)
    near3 = tree3.query_ball_point(pos, HIT_3D_M)
    near2 = tree2.query_ball_point(pos[:2], HIT_XY_M)
    matching = set(owner[near3]) & set(owner[near2])
    if matching:
        # Attribute a hit to the nearest instance satisfying both constraints,
        # which need not be the unconstrained nearest 3D instance.
        i3 = min((i for i in near3 if owner[i] in matching),
                 key=lambda i: np.linalg.norm(tree3.data[i] - pos))
        d3 = np.linalg.norm(tree3.data[i3] - pos)
    instance_id = int(owner[i3])
    d2 = np.min(np.linalg.norm(tree2.data[owner == instance_id] - pos[:2], axis=1))
    return float(d3), float(d2), instance_id, bool(matching)


def score_candidate(cand, trees, instances, query):
    pos = np.asarray(cand['pos'], dtype=np.float64)
    result = {'status': 'WRONG_TARGET', 'surface_3d_m': None, 'surface_xy_m': None,
              'nearest_instance': None, 'footprint_hit': False}
    if query in trees['positive']:
        d3, d2, instance_id, hit = _surface_match(trees['positive'][query], pos)
        result.update(surface_3d_m=float(d3), surface_xy_m=float(d2),
                      nearest_instance=instance_id)
        if hit:
            result['status'] = 'HIT'
        # Secondary: on the instance footprint and inside its height span (may float in air).
        nearest_xy = min(
            (i for i in instances if i['query'] == query and i['role'] == 'positive'),
            key=lambda i: float(np.min(np.linalg.norm(i['points'][:, :2] - pos[:2], axis=1))))
        footprint_distance = np.min(np.linalg.norm(nearest_xy['points'][:, :2] - pos[:2], axis=1))
        z = nearest_xy['points'][:, 2]
        result['footprint_hit'] = bool(
            footprint_distance <= HIT_XY_M and z.min() - VOXEL <= pos[2] <= z.max() + VOXEL)
    if result['status'] != 'HIT' and query in trees['ambiguous']:
        if _surface_match(trees['ambiguous'][query], pos)[3]:
            result['status'] = 'GT_UNRESOLVED'
    cluster = {tuple(k) for k in cand['voxel_keys']}
    target_mixed = sorted(
        inst['instance_id'] for inst in instances
        if inst['query'] == query and inst['role'] == 'positive'
        and len(cluster & inst['keys']) >= MIX_MIN_VOXELS)
    other_mixed = sorted(
        inst['instance_id'] for inst in instances
        if not inst['structural'] and inst['query'] != query
        and len(cluster & inst['keys']) >= MIX_MIN_VOXELS)
    result.update(target_instances_mixed=len(target_mixed), target_instance_ids=target_mixed,
                  other_object_instances_mixed=len(other_mixed))
    result['instance_correct'] = result['status'] == 'HIT' and len(target_mixed) <= 1
    result['footprint_instance_correct'] = result['footprint_hit'] and len(target_mixed) <= 1
    return result


def build_trees(instances):
    trees = {'positive': {}, 'ambiguous': {}}
    for role in trees:
        for query in QUERIES:
            chosen = [i for i in instances if i['query'] == query and i['role'] == role]
            if chosen:
                points = np.vstack([i['points'] for i in chosen])
                owner = np.concatenate([[i['instance_id']] * len(i['points']) for i in chosen])
                trees[role][query] = (cKDTree(points), cKDTree(points[:, :2]), owner)
    return trees


def score(args):
    """Score saved candidates against ScanNet++ instance annotations."""
    out = args.output
    prediction = json.loads((out / 'prediction_only.json').read_text())
    scene = prediction['scene']
    map_keys = set()
    with np.load(args.four_arm, allow_pickle=False) as z:
        map_keys = {tuple(k) for k in z['voxel_keys'].tolist()}
    instances = gt_instances(args.dataset / 'data' / scene)
    trees = build_trees(instances)
    inventory = []
    for inst in instances:
        if inst['query'] is None:
            continue
        observed = len(inst['keys'] & map_keys)
        inst['observed'] = observed >= OBSERVED_MIN_VOXELS
        inventory.append({'scene': scene, 'instance_id': inst['instance_id'],
                          'label': inst['label'], 'query': inst['query'], 'role': inst['role'],
                          'gt_voxels': len(inst['keys']), 'observed_voxels': observed,
                          'observed': inst['observed']})
    scored = []
    for cand in prediction['candidates']:
        row = {k: v for k, v in cand.items() if k != 'voxel_keys'}
        row.update(score_candidate(cand, trees, instances, cand['query']))
        scored.append(row)
    tasks = []
    arms = sorted({c['arm'] for c in prediction['decisions']})
    for arm in arms:
        for query in QUERIES:
            positives = [i for i in instances if i['query'] == query and i['role'] == 'positive']
            ambiguous = [i for i in instances if i['query'] == query and i['role'] == 'ambiguous']
            observed = [i for i in positives if i['observed']]
            if observed:
                kind = 'POSITIVE'
            elif positives:
                kind = 'UNOBSERVED_POSITIVE'
            elif ambiguous:
                kind = 'AMBIGUOUS_ONLY'
            else:
                kind = 'ABSENT'
            cands = sorted((c for c in scored if c['arm'] == arm and c['query'] == query),
                           key=lambda c: c['rank'])
            top = cands[0] if cands else None
            found = {c['nearest_instance'] for c in cands if c['status'] == 'HIT'}
            resolved = [c for c in cands if c['status'] != 'GT_UNRESOLVED']
            if kind == 'POSITIVE':
                outcome = ('NO_CANDIDATE' if top is None else
                           'SUCCESS' if top['instance_correct'] else
                           'MIXED_HIT' if top['status'] == 'HIT' else top['status'])
            elif kind == 'ABSENT':
                outcome = 'CORRECT_ABSTAIN' if top is None else 'FALSE_CANDIDATE'
            else:
                outcome = 'N/A_' + kind
            tasks.append({
                'scene': scene, 'arm': arm, 'query': query, 'task_kind': kind,
                'gt_instances': len(positives), 'observed_instances': len(observed),
                'candidate_count': len(cands), 'outcome': outcome,
                'top1_hit': None if kind != 'POSITIVE' else bool(top and top['status'] == 'HIT'),
                'top1_instance_correct': (None if kind != 'POSITIVE'
                                          else bool(top and top['instance_correct'])),
                'top1_footprint_instance_correct': (
                    None if kind != 'POSITIVE'
                    else bool(top and top['footprint_instance_correct'])),
                'hit_at_2': (None if kind != 'POSITIVE'
                             else any(c['status'] == 'HIT' for c in cands[:2])),
                'top1_surface_3d_m': top['surface_3d_m'] if top else None,
                'top1_surface_xy_m': top['surface_xy_m'] if top else None,
                'top1_target_instances_mixed': top['target_instances_mixed'] if top else None,
                'candidate_precision': (sum(c['status'] == 'HIT' for c in resolved) / len(resolved)
                                        if resolved and kind == 'POSITIVE' else None),
                'instance_recall': (len(found & {i['instance_id'] for i in observed})
                                    / len(observed)
                                    if observed else None),
                'mixed_candidates': sum(c['target_instances_mixed'] > 1 for c in cands),
            })
    deltas = []
    by = {(t['arm'], t['query']): t for t in tasks}
    for query in QUERIES:
        e0, e1 = by[('E0', query)], by[('E1', query)]
        if e0['task_kind'] != 'POSITIVE':
            continue
        deltas.append({
            'scene': scene, 'query': query,
            'E0_success': e0['top1_instance_correct'], 'E1_success': e1['top1_instance_correct'],
            'corrected': (not e0['top1_instance_correct']) and e1['top1_instance_correct'],
            'harmed': e0['top1_instance_correct'] and not e1['top1_instance_correct'],
            'delta_instance_recall': e1['instance_recall'] - e0['instance_recall'],
        })
    write_csv(out / 'gt_instances.csv', inventory)
    write_csv(out / 'candidates_scored.csv', scored)
    write_csv(out / 'tasks.csv', tasks)
    write_csv(out / 'paired_deltas.csv', deltas)
    print(json.dumps([{k: t[k] for k in ('arm', 'query', 'task_kind', 'outcome',
                                         'candidate_count', 'instance_recall')} for t in tasks]))


def aggregate(args):
    """Equal-weight scenes; bootstrap scenes with a fixed seed."""
    rows = []
    for path in args.runs:
        with (path / 'tasks.csv').open() as stream:
            rows.extend(csv.DictReader(stream))
    scenes = sorted({r['scene'] for r in rows})

    def scene_rate(scene_rows, field):
        vals = [r[field] == 'True' for r in scene_rows if r['task_kind'] == 'POSITIVE']
        return np.mean(vals) if vals else np.nan

    rng = np.random.default_rng(args.seed)
    result = {'scenes': scenes, 'unit': 'scene mean over POSITIVE tasks'}
    for metric in ('top1_instance_correct', 'top1_footprint_instance_correct'):
        table = {arm: np.array([
            scene_rate([r for r in rows if r['scene'] == s and r['arm'] == arm], metric)
            for s in scenes]) for arm in sorted({r['arm'] for r in rows})}
        entry = {arm: float(np.nanmean(per)) for arm, per in table.items()}
        if 'E0' in table and 'E1' in table:
            diff = table['E1'] - table['E0']
            diff = diff[np.isfinite(diff)]
            boot = [np.mean(rng.choice(diff, len(diff))) for _ in range(args.bootstrap)]
            entry['E1_minus_E0'] = float(np.mean(diff)) if len(diff) else None
            entry['E1_minus_E0_CI95'] = ([float(np.percentile(boot, 2.5)),
                                          float(np.percentile(boot, 97.5))]
                                         if len(diff) else None)
            entry['scene_n'] = int(len(diff))
        result[metric] = entry
    print(json.dumps(result, indent=2))


def main():
    """Dispatch predict, score or aggregate."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('predict', 'score'):
        p = sub.add_parser(name)
        p.add_argument('--dataset', type=Path, default=Path('/home/yk/ws/datasets/scannetpp'))
        p.add_argument('--scene', required=True)
        p.add_argument('--four-arm', type=Path, required=True)
        p.add_argument('--output', type=Path, required=True)
        if name == 'predict':
            p.add_argument('--alpha', type=Path, required=True)
            p.add_argument('--events', type=Path, required=True)
            p.add_argument('--source-run', type=Path, required=True)
            p.add_argument('--query-parameters', type=Path)
            p.add_argument('--hypothesis-options', type=Path,
                           help='JSON HypothesisOptions; default is production ranking')
    p = sub.add_parser('aggregate')
    p.add_argument('runs', type=Path, nargs='+')
    p.add_argument('--seed', type=int, default=20261108)
    p.add_argument('--bootstrap', type=int, default=10000)
    args = parser.parse_args()
    {'predict': predict, 'score': score, 'aggregate': aggregate}[args.command](args)


if __name__ == '__main__':
    main()

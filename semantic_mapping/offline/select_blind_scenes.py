"""Freeze a seeded, room-type-stratified ScanNet++ scene list before any scores.

Test scenes come only from ``nvs_sem_val``; development scenes come from
``nvs_sem_train``. Every eligible scene appears in a fixed order, so a scene
that is BLOCKED for a non-score reason (download failure, fewer registered
frames than the protocol needs, missing annotations) is replaced by the next
reserve of the same room type, then by the next reserve overall.
"""

import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
from zoneinfo import ZoneInfo

import numpy as np


# Scenes already used for development or diagnostics; never blind again.
USED_SCENES = ('06b5863f73', '1ada7a0617')
# No navigable chair/table/shelf/bed object goals are expected in these types.
EXCLUDED_TYPES = ('bathroom', 'server room', 'machine')


def eligible(scene_ids, scene_types, used=USED_SCENES, excluded=EXCLUDED_TYPES):
    """Return sorted unused scenes with a known, non-excluded room type."""
    return sorted(
        s for s in scene_ids
        if s not in used and scene_types.get(s) is not None
        and scene_types[s] not in excluded
    )


def stratified_order(scene_ids, scene_types, count, rng):
    """Return (selected, reserves) with largest-remainder type allocation."""
    by_type = {}
    for scene in scene_ids:
        by_type.setdefault(scene_types[scene], []).append(scene)
    types = sorted(by_type)
    for name in types:
        by_type[name] = [by_type[name][i] for i in rng.permutation(len(by_type[name]))]
    total = len(scene_ids)
    count = min(count, total)
    quota = {t: count * len(by_type[t]) / total for t in types}
    allocation = {t: int(np.floor(quota[t])) for t in types}
    remainder = sorted(types, key=lambda t: (-(quota[t] - allocation[t]), t))
    for name in remainder[:count - sum(allocation.values())]:
        allocation[name] += 1
    selected = [s for t in types for s in by_type[t][:allocation[t]]]
    reserves = [s for t in types for s in by_type[t][allocation[t]:]]
    selected = [selected[i] for i in rng.permutation(len(selected))]
    reserves = [reserves[i] for i in rng.permutation(len(reserves))]
    return selected, reserves


def select(dataset, seed, test_count, dev_count):
    """Return ordered test/dev rows, selected scenes first and reserves after."""
    scene_types = json.loads((dataset / 'metadata/scene_types.json').read_text())
    val = (dataset / 'splits/nvs_sem_val.txt').read_text().split()
    train = (dataset / 'splits/nvs_sem_train.txt').read_text().split()
    rng = np.random.default_rng(seed)
    rows = []
    for role, split, ids, count in (
        ('test', 'nvs_sem_val', val, test_count),
        ('dev', 'nvs_sem_train', train, dev_count),
    ):
        selected, reserves = stratified_order(
            eligible(ids, scene_types), scene_types, count, rng)
        for order, scene in enumerate(selected + reserves, start=1):
            rows.append({
                'scene_id': scene, 'type': scene_types[scene], 'split': split,
                'role': role if order <= len(selected) else role + '_reserve',
                'order': order,
            })
    return rows


def main():
    """Write the frozen scene manifest; refuses to overwrite an output."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', type=Path, default=Path('/home/yk/ws/datasets/scannetpp'))
    parser.add_argument('--seed', type=int, default=20261108)
    parser.add_argument('--test-count', type=int, default=20)
    parser.add_argument('--dev-count', type=int, default=4)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = select(args.dataset, args.seed, args.test_count, args.dev_count)
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / 'scene_manifest.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary = {
        'created': datetime.now(ZoneInfo('Asia/Taipei')).isoformat(timespec='seconds'),
        'seed': args.seed, 'test_count': args.test_count, 'dev_count': args.dev_count,
        'used_scenes_excluded': USED_SCENES, 'excluded_types': EXCLUDED_TYPES,
        'replacement_rule': (
            'BLOCKED only for download failure, too few registered frames or missing '
            'annotations; take the next reserve of the same type, else the next reserve. '
            'Never replace a scene because of its scores.'),
        'frontend_training_rule': (
            'E2/E3 training/validation scenes must come from nvs_sem_train and exclude '
            'all selected dev scenes and dev_reserve scenes already used for development; '
            'unused dev_reserve scenes remain eligible. Test scenes never enter training.'),
        'counts': {r: sum(row['role'] == r for row in rows)
                   for r in ('test', 'test_reserve', 'dev', 'dev_reserve')},
    }
    (args.output / 'selection.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()

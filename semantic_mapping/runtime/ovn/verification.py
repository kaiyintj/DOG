"""Project instance bounds and verify detections with the G2e score margin."""

import csv
from itertools import product
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

TAU = .5
THETA = -.10
FRAME_COUNT = 6
WAIT_SIM_SEC = 10.
IMAGE_SIZE = (640, 480)
VERIFY_POLICIES = ('none', 'static', 'near', 'far')
PARTITION_VARIANTS = ('P0', 'P1', 'P1-C')
DEFAULT_VERIFICATION_PARTITION = 'P0'
PARTITION_FILENAME = 'small_house_g3_v2_partition_20261119.csv'
WORDS = ('chair', 'table', 'coffee table', 'dining table', 'desk', 'bed', 'sofa', 'shelf', 'door')
# V0 instance discovery and center matching also use this G3.8/G4.0 P0 mapping.
CLASSES = {
    'chair': 'chair',
    **dict.fromkeys(WORDS[1:5], 'table'),
    'sofa': 'sofa',
    'sofa, couch, lounge': 'sofa',
    'bed': 'bed',
    'bed ': 'bed',
}
QUERY_CATEGORIES = frozenset(CLASSES.values())


def load_verification_partition(path):
    by_query = {}
    with Path(path).open(newline='') as stream:
        for row in csv.DictReader(stream):
            by_query.setdefault(row['query_class'], {})[row['label']] = row['group']
    return by_query


def transform(msg):
    tr, rot = msg.transform.translation, msg.transform.rotation
    return (np.array([tr.x, tr.y, tr.z]),
            Rotation.from_quat([rot.x, rot.y, rot.z, rot.w]))


def aabb_corners(aabb):
    low, high = np.asarray(aabb)
    return np.asarray(list(product(*zip(low, high))))


def camera_pixels(corners, camera_position, camera_rotation, intrinsics):
    """Project the corners on the positive-depth side of the optical frame."""
    local = camera_rotation.inv().apply(corners - camera_position)
    front = local[local[:, 2] > 1e-6]
    homogeneous = front @ intrinsics.T
    return homogeneous[:, :2] / homogeneous[:, 2:3]


def projection_box(aabb, position, rotation, intrinsics, width, height):
    pixels = camera_pixels(aabb_corners(aabb), position, rotation, intrinsics)
    if not len(pixels):
        return None
    low, high = np.clip([pixels.min(0), pixels.max(0)], 0, [width, height])
    return np.r_[low, high].tolist()


def iou(a, b):
    ax, ay, ar, ab = a
    bx, by, br, bb = b
    intersection = max(0, min(ar, br) - max(ax, bx)) * max(0, min(ab, bb) - max(ay, by))
    union = max(0, ar - ax) * max(0, ab - ay) + max(0, br - bx) * max(0, bb - by) - intersection
    return intersection / union if union > 0 else 0.


def gate(group, overlaps, tau):
    """G2e's highest-overlap-label decision and margin, copied from evaluate_gate.py."""
    matches = [item for overlap, item in overlaps if overlap >= tau]
    best = max(matches, key=lambda item: item['score'], default=None)
    same = max((item['score'] for item in matches if item['group'] == group), default=0.)
    other = max((item['score'] for item in matches if item['group'] != group), default=0.)
    if best is None:
        return dict(v2_top_label=None, v2_top_score=None, verdict='NONE', margin=0.)
    return dict(v2_top_label=best['label'], v2_top_score=best['score'],
                verdict='ACCEPT' if best['group'] == group else 'REJECT', margin=same - other)


def verify_frame(category, projected, v0, v2, *, verification_partition='P0',
                 partition_table=None, class_mapping=CLASSES):
    if verification_partition not in PARTITION_VARIANTS:
        raise ValueError(f'Unknown verification partition: {verification_partition}')
    if projected is None:
        return dict(v0_candidate=None, margin=None, verdict='NO_PROJECTION')
    x0, y0, x1, y1 = projected
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    matches = (item for item in v0 if class_mapping.get(item['label']) == category
               and item['box'][0] <= cx <= item['box'][2]
               and item['box'][1] <= cy <= item['box'][3])
    candidate = max(matches, key=lambda item: item['score'], default=None)
    if candidate is None:
        return dict(v0_candidate=None, margin=None, verdict='NO_MATCH')
    groups = None if verification_partition == 'P0' else partition_table[category]
    overlaps = []
    for item in v2:
        label = item['label']
        if groups is None:
            group = class_mapping.get(label)
        else:
            partition_group = groups[label]
            if verification_partition == 'P1-C' and partition_group == 'B':
                continue
            group = category if partition_group == 'P' else None
        overlaps.append((iou(candidate['box'], item['box']), dict(item, group=group)))
    result = gate(category, overlaps, TAU)
    if result['verdict'] != 'NONE':
        result['verdict'] = 'ACCEPT' if result['margin'] >= THETA else 'REJECT'
    return dict(result, v0_candidate=candidate)


def viewpoint_score(frames):
    """Return the fourth-largest margin for a completed six-frame verification."""
    margins = [frame['margin'] if frame['verdict'] in ('ACCEPT', 'REJECT') else -1.
               for frame in frames]
    return sorted(margins, reverse=True)[3]


def viewpoint_verdict(frames):
    """Apply the frozen four-of-six rule to frame verdicts."""
    decisions = [frame['verdict'] for frame in frames]
    if decisions.count('ACCEPT') >= 4:
        return 'ACCEPT'
    return 'REJECT' if 'REJECT' in decisions else 'NO_EVIDENCE'

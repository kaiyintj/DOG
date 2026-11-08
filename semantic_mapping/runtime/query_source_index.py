"""Bounded query-side provenance; no changes to semantic fusion or safety."""
from collections import OrderedDict

import numpy as np


class QuerySourceIndex:
    def __init__(self, max_sources=32):
        if max_sources < 1:
            raise ValueError('max_sources must be positive')
        self.max_sources = max_sources
        self.sources = OrderedDict()

    def clear(self):
        self.sources.clear()

    def record(self, source_id, base_pose, camera_pose, contributions, observation_ns):
        """Record exact image-time poses and only positive admitted updates."""
        identity = tuple(source_id)
        if identity in self.sources:
            return False
        poses = [np.asarray(p, dtype=float) for p in (base_pose, camera_pose)]
        if any(p.shape != (4, 4) or not np.isfinite(p).all() for p in poses):
            raise ValueError('Expected finite 4x4 poses')
        support = {tuple(k): (float(e), np.array(p, copy=True))
                   for k, (e, p) in contributions.items() if e > 0}
        if not support:
            return False
        self.sources[identity] = dict(base_pose=poses[0].copy(), camera_pose=poses[1].copy(),
                                      observation_ns=int(observation_ns), support=support)
        while len(self.sources) > self.max_sources:
            self.sources.popitem(last=False)
        return True

    def supporting_views(self, voxel_keys, class_id, live_keys=None):
        """Return predicted class support, not proof of object identity/visibility."""
        keys = set(map(tuple, voxel_keys))
        if live_keys is not None:
            keys.intersection_update(live_keys)
        result = []
        for identity, source in self.sources.items():
            support = [(k, e, p) for k, (e, p) in source['support'].items()
                       if k in keys and int(np.argmax(p)) == class_id]
            if support:
                result.append(dict(source_id=identity, image_ns=int(identity[1]),
                    observation_ns=source['observation_ns'],
                    base_pose=source['base_pose'].tolist(), camera_pose=source['camera_pose'].tolist(),
                    supported_keys=[k for k, _, _ in support],
                    query_evidence=sum(e * float(p[class_id]) for _, e, p in support),
                    status='PREDICTED_SUPPORT_ONLY', traversability='UNVERIFIED'))
        return result

"""Exercise the shared viewpoint verdict through both OVN consumers."""

from concurrent.futures import Future
import json
from types import SimpleNamespace

import pytest

from semantic_mapping.runtime.ovn.detector import Detector
from semantic_mapping.runtime.ovn.task_manager import TaskManager
from semantic_mapping.runtime.ovn.verification import THETA


@pytest.mark.parametrize(('votes', 'expected'), [
    ('RRRRRR', 'REJECT'),
    ('ARRRRR', 'REJECT'),
    ('AARRRR', 'REJECT'),
    ('AAARRR', 'REJECT'),
    ('AAAARR', 'ACCEPT'),
    ('AAAAAR', 'ACCEPT'),
    ('AAAAAA', 'ACCEPT'),
    ('AAAPMN', 'NO_EVIDENCE'),
    ('PPMMNN', 'NO_EVIDENCE'),
    ('AAAAMN', 'ACCEPT'),
])
def test_detector_archive_and_task_manager_share_frozen_viewpoint_rule(votes, expected):
    # Real P0 frame decisions, with inference replaced by completed futures.
    box = [0, 0, 20, 20]
    chair = {'label': 'chair', 'score': .8, 'box': box}
    table = {'label': 'table', 'score': .8, 'box': box}
    frames = []
    for index, vote in enumerate(votes):
        frame = dict(stamp_ns=index, projected_box=None if vote == 'P' else box,
                     v0=[] if vote == 'M' else [chair])
        future = None
        if vote != 'P':
            future = Future()
            future.set_result({'A': [chair], 'R': [table]}.get(vote, []))
        frames.append((frame, future))

    records, published = [], []
    detector = SimpleNamespace(
        verification={'request': {'request_id': '7:1', 'category': 'chair'}, 'frames': frames},
        verification_partition='P0', partition_table=None,
        append_record=lambda name, response: records.append((name, response)),
        verify_results=SimpleNamespace(publish=published.append))
    Detector.poll_verification(detector)
    assert detector.verification is None
    assert len(records) == len(published) == 1
    name, archived = records[0]
    assert name == 'verify.jsonl' and archived == json.loads(published[0].data)
    frame_verdicts = {'A': 'ACCEPT', 'R': 'REJECT', 'P': 'NO_PROJECTION',
                      'M': 'NO_MATCH', 'N': 'NONE'}
    assert [frame['verdict'] for frame in archived['frames']] == [
        frame_verdicts[vote] for vote in votes]
    assert archived['verdict'] == expected
    assert (archived['s'] >= THETA) == (expected == 'ACCEPT')

    decisions = []
    manager = SimpleNamespace(
        state='VERIFY_WAIT', started=0., time=lambda: 2.,
        verification={'request_id': '7:1', 'request_stamp': 1.},
        finish_verification=lambda *args: decisions.append(args))
    TaskManager.verify_result(manager, published[0])
    assert decisions == [(expected, 'frame_verdict', archived['frames'])]

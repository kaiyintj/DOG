"""Exercise the shared viewpoint verdict through both OVN consumers."""

from concurrent.futures import Future
import json
from types import MethodType, SimpleNamespace

import pytest

from semantic_mapping.runtime.ovn.detector import Detector
from semantic_mapping.runtime.ovn.task_manager import TaskManager
from semantic_mapping.runtime.ovn.verification import THETA, WAIT_SIM_SEC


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
    ('AAAANE', 'ACCEPT'),
    ('AAANNE', 'NO_EVIDENCE'),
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
            if vote == 'E':
                future.set_exception(RuntimeError('simulated V2 failure'))
            else:
                future.set_result({'A': [chair], 'R': [table]}.get(vote, []))
        frames.append((frame, future))

    records, published, errors = [], [], []
    detector = SimpleNamespace(
        verification=dict(request={'request_id': '7:1', 'category': 'chair'},
                          frames=frames, requested_ns=0),
        verification_partition='P0', partition_table=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)),
        get_logger=lambda: SimpleNamespace(error=errors.append),
        append_record=lambda name, response: records.append((name, response)),
        verify_results=SimpleNamespace(publish=published.append))
    Detector.poll_verification(detector)
    assert detector.verification is None
    assert len(records) == len(published) == 1
    name, archived = records[0]
    assert name == 'verify.jsonl' and archived == json.loads(published[0].data)
    frame_verdicts = {'A': 'ACCEPT', 'R': 'REJECT', 'P': 'NO_PROJECTION',
                      'M': 'NO_MATCH', 'N': 'NONE', 'E': 'NONE'}
    assert [frame['verdict'] for frame in archived['frames']] == [
        frame_verdicts[vote] for vote in votes]
    assert archived['verdict'] == expected
    assert (archived['s'] >= THETA) == (expected == 'ACCEPT')
    assert errors == ['V2 verification inference failed: simulated V2 failure'] * votes.count('E')
    for vote, frame in zip(votes, archived['frames']):
        if vote == 'E':
            assert frame['v2_detections'] == []

    decisions = []
    manager = SimpleNamespace(
        state='VERIFY_WAIT', started=0., time=lambda: 2.,
        verification={'request_id': '7:1', 'request_stamp': 1.},
        finish_verification=lambda *args: decisions.append(args))
    TaskManager.verify_result(manager, published[0])
    assert decisions == [(expected, 'frame_verdict', archived['frames'])]


@pytest.mark.parametrize('attribute_pending', [False, True])
def test_detector_discards_completed_results_at_wait_deadline(attribute_pending):
    box = [0, 0, 20, 20]
    chair = {'label': 'chair', 'score': .8, 'box': box}
    completed = Future()
    completed.set_result([chair])
    pending = dict(request=dict(request_id='7:1', category='chair'), requested_ns=1,
                   frames=[(dict(projected_box=box, v0=[chair]), completed) for _ in range(6)])
    if attribute_pending:
        pending['request']['attribute_query'] = dict(colors=['red'])
        result = Future()
        result.set_result([dict(verdict='ACCEPT', margin=.8, attribute_votes={
            'color': dict(verdict='ACCEPT', margin=.1)}) for _ in range(6)])
        pending['attribute_future'] = result
    records, published = [], []
    now = pending['requested_ns'] + int(WAIT_SIM_SEC * 1e9)
    detector = SimpleNamespace(
        verification=pending, verification_partition='P0', partition_table=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now)),
        append_record=lambda name, response: records.append((name, response)),
        verify_results=SimpleNamespace(publish=published.append))
    detector.clear_verification = MethodType(Detector.clear_verification, detector)
    detector.publish_verification = MethodType(Detector.publish_verification, detector)
    Detector.poll_verification(detector)
    assert detector.verification is None
    assert records == published == []


@pytest.mark.parametrize('frame_count', [3, 5])
def test_incomplete_pure_category_frames_are_no_evidence(frame_count):
    records, published, decisions = [], [], []
    detector = SimpleNamespace(
        verification={}, verification_partition='P0',
        append_record=lambda name, response: records.append((name, response)),
        verify_results=SimpleNamespace(publish=published.append))
    frames = [dict(verdict='ACCEPT', margin=.8)] * frame_count
    Detector.publish_verification(detector, dict(request_id='7:1', category='chair'), frames)
    name, archived = records[0]
    assert name == 'verify.jsonl' and archived == json.loads(published[0].data)
    assert archived['verdict'] == 'NO_EVIDENCE' and archived['s'] is None

    manager = SimpleNamespace(
        state='VERIFY_WAIT', started=0., time=lambda: 2.,
        verification=dict(request_id='7:1', request_stamp=1.),
        finish_verification=lambda *args: decisions.append(args))
    message = SimpleNamespace(data=json.dumps(dict(archived, verdict='ACCEPT')))
    TaskManager.verify_result(manager, message)
    assert decisions == [('NO_EVIDENCE', 'incomplete_frames', frames)]

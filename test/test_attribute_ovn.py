"""Stage 2 regression contracts; GPU and Gazebo acceptance are separate native runs."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import sys
from threading import Event, Lock
from types import MethodType, SimpleNamespace

import numpy as np
import pytest
import yaml

from semantic_mapping.gazebo.indoor_benchmark import _load_case
from semantic_mapping.runtime.ovn.attribute_verification import (
    attribute_vote, combined_verdict, foreground_crop, raw_crop,
)
from semantic_mapping.runtime.ovn.detector import Detector
from semantic_mapping.runtime.ovn.query_parser import (
    load_aliases, parse_query, query_vocabulary,
)
from semantic_mapping.runtime.ovn.task_manager import TaskManager
from semantic_mapping.runtime.ovn.verification import CLASSES, WORDS


@pytest.mark.parametrize('text,category,dims', [
    ('chair', 'chair', {}), ('COUCH', 'sofa', {}), ('coffee table', 'table', {}),
    ('grey sofa', 'sofa', {'color': 'gray'}),
    ('wooden dining table', 'table', {'material': 'wooden'}),
    ('red wooden office chair', 'chair',
     {'color': 'red', 'material': 'wooden', 'style': 'office'}),
    ('{"category":"chair","color":"RED","attributes":["wooden"]}', 'chair',
     {'color': 'red', 'material': 'wooden'}),
    ('{"category":"chair","colors":[" GREY "]}', 'chair', {'color': 'gray'}),
    ('chest of drawers', 'dresser', {}),
    ('{"category":"chest of drawers"}', 'dresser', {}),
    ('green ottoman', 'ottoman', {'color': 'green'}),
    ('fridge', 'refrigerator', {}),
])
def test_parser(text, category, dims):
    q = parse_query(text, load_aliases(Path(__file__).parents[1]/'config/ovn_vocabulary.yaml'))
    assert q.category == category and q.dimensions == dims
    assert q.raw_query == text


@pytest.mark.parametrize('text', [
    'floor', 'red blue chair', 'chair near table', '{"category":"red chair"}',
    'dark red ball', 'ball on stool', '{"category":"dark red chair"}',
    '{"category":"chair on table"}', '{"category":"chair","color":"wooden"}',
    '{"category":"chair","colors":["red","office"]}',
    '{"category":"chair","color":"invisible"}',
])
def test_parser_rejects_unsupported(text):
    with pytest.raises(ValueError):
        parse_query(text)


def test_dynamic_vocab_and_exact_restore():
    aliases = load_aliases(Path(__file__).parents[1]/'config/ovn_vocabulary.yaml')
    expanded = ['chair', 'sofa, couch, lounge', 'refrigerator, fridge', 'other']
    v0, v2, groups = query_vocabulary('refrigerator', aliases, expanded)
    assert v0 == [*WORDS, 'refrigerator']
    assert v2 == [*expanded, 'refrigerator']
    assert groups['refrigerator, fridge'] == 'refrigerator'
    assert query_vocabulary('chair', aliases, expanded) == (list(WORDS), expanded, CLASSES)
    assert query_vocabulary('ottoman', aliases, expanded)[0][-1] == 'ottoman'


def test_detector_active_query_round_trip_restores_frozen_vocab(monkeypatch):
    monkeypatch.setitem(sys.modules, 'clip', SimpleNamespace(load=lambda: None))
    v0, v2, acknowledgements = [], [], []
    expanded = ['chair', 'sofa, couch, lounge', 'other']
    detector = SimpleNamespace(
        active_query_id=None, vocab_category=None, verification=None,
        query_aliases=load_aliases(), clip_cache='test-cache', v2_words=expanded,
        model=SimpleNamespace(set_classes=v0.append),
        verifier=SimpleNamespace(set_classes=v2.append), v2_lock=Lock(),
        verification_partition='P0',
        active_query_ack=SimpleNamespace(publish=acknowledgements.append))
    detector.clear_verification = MethodType(Detector.clear_verification, detector)

    for query_id, category in enumerate(('ottoman', 'chair'), start=1):
        payload = dict(parse_query(category).as_dict(), query_id=query_id)
        Detector.active_query(detector, SimpleNamespace(data=json.dumps(payload)))
        ack = json.loads(acknowledgements[-1].data)
        assert ack == dict(query_id=query_id, category=category, ready=True,
                           v0_words=v0[-1], v2_words=v2[-1], attribute_words_in_v0=False)
        assert detector.active_query_id == query_id and detector.vocab_category == category
        assert detector.class_mapping == ({**CLASSES, 'ottoman': 'ottoman'}
                                          if category == 'ottoman' else CLASSES)
    assert v0 == [[*WORDS, 'ottoman'], list(WORDS)]
    assert v2 == [[*expanded, 'ottoman'], expanded]
    assert detector.v2_words == ['chair', 'sofa, couch, lounge', 'other']


def test_sparse_lidar_is_raw_not_no_evidence_and_tight_preserves_foreground():
    image = np.zeros((100, 100, 3), np.uint8)
    image[:] = (35, 80, 20)
    image[20:55, 30:65] = (12, 15, 230)
    box = [10, 10, 90, 90]
    points = np.asarray([(x, y) for x in range(35, 60, 4) for y in range(25, 50, 4)])
    xyz = np.ones((len(points), 3))
    located = {'aabb': [[0, 0, 0], [2, 2, 2]]}
    raw, _ = raw_crop(image, box)
    fallback, info = foreground_crop(image, box, xyz[:8], points[:8], located)
    assert info['crop_source'] == 'raw_bbox' and info['points'] == 8
    np.testing.assert_array_equal(raw, fallback)
    tight, info = foreground_crop(image, box, xyz, points, located)
    assert info['crop_source'] == 'lidar_fg' and info['points'] >= 20
    assert tight.shape[0] < raw.shape[0] and tight.shape[1] < raw.shape[1]
    assert np.any(np.all(tight == [12, 15, 230], axis=-1))
    assert not np.any(np.all(tight == 127, axis=-1))
    # Physical small-frame gate is disabled (valid 8px crop still usable).
    assert raw_crop(image, [0, 0, 10, 10])[0] is not None


def frames(color='AAAARR', material='AAAAAA', category='AAAAAA'):
    def vote(v):
        return {'margin': {'A': .01, 'R': -.02, 'N': None}[v],
                'verdict': {'A': 'ACCEPT', 'R': 'REJECT', 'N': 'NONE'}[v]}

    return [dict(vote(c), attribute_votes={'color': vote(a), 'material': vote(b)})
            for a, b, c in zip(color, material, category)]


def test_frozen_and_and_4of6():
    q = parse_query('red wooden chair').as_dict()
    assert attribute_vote({'red': .006, 'blue': .0}, 'red')['verdict'] == 'ACCEPT'
    assert attribute_vote({'red': .004, 'blue': .0}, 'red')['verdict'] == 'REJECT'
    assert combined_verdict(frames(), q)['verdict'] == 'ACCEPT'
    assert combined_verdict(frames(color='AAARRR'), q)['failure_reason'] == 'attribute_rejected'
    decision = combined_verdict(frames(material='AAANNN'), q)
    assert decision['failure_reason'] == 'attribute_no_evidence'
    assert combined_verdict(frames(category='AAARRR'), q)['failure_reason'] == 'category_rejected'
    assert combined_verdict(frames()[:5], q)['verdict'] == 'NO_EVIDENCE'


def test_archive_is_same_as_online_decision_and_ignores_claimed_verdict():
    q = parse_query('red chair').as_dict()
    verified = frames(color='AAARRR')
    logs, pubs, decisions = [], [], []
    req = {'request_id': '1:1', 'category': 'chair', 'attribute_query': q}
    detector = SimpleNamespace(
        verification={}, verification_partition='P0', append_record=lambda _, v: logs.append(v),
        verify_results=SimpleNamespace(publish=pubs.append))
    Detector.publish_verification(detector, req, verified)
    assert logs[0] == json.loads(pubs[0].data)
    assert logs[0]['failure_reason'] == 'attribute_rejected'
    data = dict(logs[0], verdict='ACCEPT')
    mgr = SimpleNamespace(state='VERIFY_WAIT', started=0., time=lambda: 2.,
                          verification=dict(request_id='1:1', request_stamp=1., attribute_query=q),
                          finish_verification=lambda *args: decisions.append(args))
    TaskManager.verify_result(mgr, SimpleNamespace(data=json.dumps(data)))
    assert decisions[0][:2] == ('REJECT', 'attribute_rejected')


@pytest.mark.parametrize('detail,verdict', [
    ('attribute_rejected', 'REJECT'), ('attribute_no_evidence', 'NO_EVIDENCE'),
])
def test_attribute_revisit_waits_one_meter_and_blacklists_second(detail, verdict):
    progress = dict(viewpoint_count=0, cooldown_count=0,
                    cooldown_position=None, previous_viewpoint=None)
    events, rejected = [], []
    query = parse_query('blue chair').as_dict()
    context = dict(instance_id=3, request_id='1:1', category='chair', centroid=[0, 0, 0],
                   viewpoint=None, attribute_query=query)
    mgr = SimpleNamespace(
        verification=context, verification_progress={3: progress},
        robot=np.array([0., 0.]), verify_started=0., time=lambda: 1., verify_policy='static',
        emit=lambda *a, **k: events.append((a, k)),
        set_state=lambda *a, **k: events.append((a, k)),
        reject_instance=rejected.append)
    TaskManager.finish_verification(mgr, verdict, detail)
    assert progress['cooldown_position'] == [0., 0.] and not rejected
    mgr.robot = np.array([.99, 0.])
    TaskManager.release_cooldowns(mgr)
    assert progress['cooldown_position'] is not None
    mgr.robot = np.array([1., 0.])
    TaskManager.release_cooldowns(mgr)
    assert progress['cooldown_position'] is None
    TaskManager.finish_verification(mgr, verdict, detail)
    assert rejected == [detail] and progress['viewpoint_count'] == 2


@pytest.fixture
def attribute_manager():
    events = []
    manager = SimpleNamespace(
        state='CHECK', instance=dict(id=3, category='chair', centroid=[1., 0., 0.],
                                     aabb=[[0.] * 3, [1.] * 3]),
        query_id=7, attribute_query=parse_query('blue chair').as_dict(),
        verification_attempt=0, verification_progress={}, verify_policy='static',
        robot=np.array([0., 0.]), time=lambda: 2., started=0., bad_instances=set(),
        emit=lambda reason, **data: events.append((reason, data)))
    for method in ('start_verification', 'finish_verification', 'release_cooldowns',
                   'reject_instance', 'next_viewpoint', 'set_state'):
        setattr(manager, method, MethodType(getattr(TaskManager, method), manager))
    manager.start_verification()
    return manager, manager.verification_progress[3], events


def test_attribute_failure_keeps_non_perceptual_budget_separate(attribute_manager):
    manager, progress, events = attribute_manager
    manager.finish_verification('REJECT', 'attribute_rejected')
    assert progress['attribute_failures'] == 1 and progress['cooldown_count'] == 0
    for count in (1, 2, 3):
        manager.robot[0] += 1.
        manager.release_cooldowns()
        manager.start_verification()
        manager.finish_verification('NO_EVIDENCE', 'spin_aborted')
        assert progress['cooldown_count'] == count and progress['attribute_failures'] == 1
        assert manager.bad_instances == ({3} if count == 3 else set())
    assert events[-1] == ('verification_unreachable', dict(instance_id=3))


def test_first_step_b_failure_revisits_even_after_step_a_failure(attribute_manager):
    manager, progress, events = attribute_manager

    def send_votes(verified):
        ctx = manager.verification
        ctx.update(viewpoint=manager.robot.tolist(), request_stamp=1.)
        manager.state = 'VERIFY_WAIT'
        payload = dict(query_id=7, request_id=ctx['request_id'], frames=verified)
        TaskManager.verify_result(manager, SimpleNamespace(data=json.dumps(payload)))
        decision = [data for reason, data in events if reason == 'verification_decision'][-1]
        assert decision['query_id'] == 7 and decision['request_id'] == ctx['request_id']
        return decision['detail']

    assert send_votes(frames(category='AAARRR')) == 'category_rejected'
    assert progress['viewpoint_count'] == 1 and progress['attribute_failures'] == 0
    TaskManager.verify_move(manager)  # No independent static viewpoint at the same position.
    assert progress['cooldown_position'] == [0., 0.] and progress['cooldown_count'] == 1
    manager.robot = np.array([1., 0.])
    manager.release_cooldowns()
    assert progress['cooldown_position'] is None
    manager.start_verification()
    assert send_votes(frames(color='AAARRR')) == 'attribute_rejected'
    assert progress['attribute_failures'] == 1 and progress['cooldown_count'] == 1
    assert progress['cooldown_position'] == [1., 0.] and not manager.bad_instances
    manager.robot = np.array([1.99, 0.])
    manager.release_cooldowns()
    assert progress['cooldown_position'] == [1., 0.]
    manager.robot = np.array([2., 0.])
    manager.release_cooldowns()
    assert progress['cooldown_position'] is None
    manager.start_verification()
    assert send_votes(frames(color='AAARRR')) == 'attribute_rejected'
    assert progress['attribute_failures'] == 2 and manager.bad_instances == {3}


@pytest.mark.parametrize('text, preload', [('blue chair', True), ('chair', False)])
def test_requery_preserves_map_and_preloads_only_for_attributes(text, preload):
    instance = {'id': 1, 'category': 'chair', 'centroid': [1., 2., 3.]}
    mapped = [instance]
    status, published = [], []
    mgr = SimpleNamespace(
        query_aliases=load_aliases(), verify_policy='static',
        verification_partition='P0', state='DONE', sent=None, bad_instances={1},
        verification_progress={1: {'viewpoint_count': 2}}, explore_targets=[(0, 0)],
        frontier_visits=[(0, 0)], frontier_failures=[(0, 0)], instances=mapped,
        reset_spin=lambda: None, query_id=1, time=lambda: 50., vocab_category=None,
        emit=lambda *a, **kw: status.append((a, kw)),
        active_query=SimpleNamespace(publish=published.append))

    def set_state(state, reason, **details):
        mgr.state = state
        status.append((reason, details))

    mgr.set_state = set_state
    TaskManager.query(mgr, SimpleNamespace(data=text))
    assert mgr.instances is mapped and mapped == [instance]
    assert mgr.query_id == 2 and mgr.category == 'chair'
    assert not mgr.bad_instances and not mgr.verification_progress
    assert mgr.state == 'LOOK_AROUND'
    if preload:
        assert mgr.attribute_query['colors'] == ['blue']
        notice, = (json.loads(message.data) for message in published)
        assert notice['query_id'] == 2
        assert notice['preload_attribute_encoder'] is True
        assert notice['preload_only'] is True
    else:
        assert mgr.attribute_query is None and not published


def test_detector_attribute_scoring_uses_raw_fallback_and_records_all_frames():
    q = parse_query('red chair').as_dict()
    image = np.full((30, 30, 3), 80, np.uint8)
    inputs = [(image, None, None, None, None)]*6
    votes = [dict(v0_candidate={'box': [0, 0, 30, 30]}) for _ in range(6)]
    profiles = []
    encoder = SimpleNamespace(score=lambda category, dims, crops: [
        {'color': {'red': .2, 'blue': .1}} for _ in crops])
    detector = SimpleNamespace(
        attribute_encoder=encoder, append_record=lambda n, d: profiles.append(d))
    request = {'request_id': '1:1', 'category': 'chair', 'attribute_query': q}
    result = Detector.score_attributes(detector, votes, inputs, request)
    assert len(result) == 6 and all(f['crop_source'] == 'raw_bbox' for f in result)
    assert all(f['attribute_votes']['color']['verdict'] == 'ACCEPT' for f in result)
    assert profiles[0]['valid_crops'] == 6 and profiles[0]['lidar_crops'] == 0


def test_stale_query_result_does_not_end_current_verification():
    """Reject stale or missing IDs when the current request carries an ID."""
    verdicts = []
    manager = SimpleNamespace(
        state='VERIFY_WAIT', query_id=4, started=0., time=lambda: 2.,
        verification={'request_id': '7:1', 'request_stamp': 1., 'query_id': 4},
        finish_verification=lambda *args: verdicts.append(args))
    frames = [{'verdict': 'ACCEPT'}] * 6
    for query in ({'query_id': 3}, {}, {'query_id': 4}):
        message = SimpleNamespace(data=json.dumps(dict(request_id='7:1', frames=frames, **query)))
        TaskManager.verify_result(manager, message)
        assert len(verdicts) == int(query.get('query_id') == 4)


def test_stale_detector_request_preserves_pending_frames():
    """Keep the active request and echo the ID in the published record."""
    old = {'frames': ['pending']}
    detector = SimpleNamespace(
        active_query_id=4, vocab_category='chair', verification=old,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)))
    detector.clear_verification = lambda: setattr(detector, 'verification', None)
    Detector.verify_request(detector, SimpleNamespace(data='{"category":"chair","query_id":3}'))
    assert detector.verification is old
    Detector.verify_request(detector, SimpleNamespace(data='{"category":"chair","query_id":5}'))
    assert detector.active_query_id == 5
    assert detector.verification['request']['query_id'] == 5

    response = []
    detector.append_record = lambda filename, data: response.append((filename, data))
    detector.verify_results = SimpleNamespace(
        publish=lambda msg: response.append(json.loads(msg.data)))
    detector.verification_partition = 'P0'
    Detector.publish_verification(
        detector, detector.verification['request'],
        [{'verdict': 'ACCEPT', 'margin': .5}] * 6)
    assert response[0][0] == 'verify.jsonl'
    assert response[0][1] == response[1]
    assert response[1]['query_id'] == 5


@pytest.mark.parametrize('load_fails', [False, True])
def test_attribute_preload_is_single_flight_and_scoring_never_loads(monkeypatch, load_fails):
    """Exercise duplicate notices while the worker owns the model loader."""
    entered, unblock = Event(), Event()
    loads, records, errors, acknowledgements = [], [], [], []
    image = np.full((30, 30, 3), 80, np.uint8)
    query = parse_query('red chair').as_dict()
    frames_to_score = [dict(v0_candidate={'box': [0, 0, 30, 30]})]
    inputs = [(image, None, None, None, None)]
    request = dict(request_id='1:1', query_id=1, category='chair', attribute_query=query)

    def encoder_factory(path):
        loads.append(path)
        entered.set()
        assert unblock.wait(5)
        if load_fails:
            raise RuntimeError('cache unavailable')
        return SimpleNamespace(score=lambda *args: [{'color': {'red': .2, 'blue': .1}}])

    monkeypatch.setattr('semantic_mapping.runtime.ovn.detector.Siglip', encoder_factory)
    with ThreadPoolExecutor(max_workers=1) as worker:
        detector = SimpleNamespace(
            active_query_id=None, attribute_encoder=None, attribute_preload=None,
            attribute_config='test-cache', verifier=object(), verification_partition='P0',
            verify_worker=worker,
            active_query_ack=SimpleNamespace(publish=acknowledgements.append),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1)),
            get_logger=lambda: SimpleNamespace(info=lambda _: None, error=errors.append),
            append_record=lambda name, data: records.append((name, data)))
        for method in ('schedule_attribute_preload', 'preload_attribute_encoder', 'active_query',
                       'attribute_preload_done', 'publish_preload_status'):
            setattr(detector, method, MethodType(getattr(Detector, method), detector))
        payload = dict(category='chair', query_id=1, preload_only=True,
                       preload_attribute_encoder=True)
        message = SimpleNamespace(data=json.dumps(payload))
        detector.active_query(message)
        try:
            assert entered.wait(5), errors
            active = detector.attribute_preload
            detector.active_query(message)
            assert detector.attribute_preload is active
            scoring = worker.submit(Detector.score_attributes, detector, frames_to_score,
                                    inputs, request)
            assert not scoring.done()
        finally:
            unblock.set()
        frame, = scoring.result(5)
    assert loads == ['test-cache']
    preload, score = records
    assert preload[0] == 'attribute_preload.jsonl' and preload[1]['ready'] is not load_fails
    assert score[1]['encoder_load_ms'] == 0
    assert score[1]['encoder_ready'] is not load_fails
    assert frame['attribute_votes']['color']['verdict'] == ('NONE' if load_fails else 'ACCEPT')
    assert bool(errors) is load_fails
    assert acknowledgements
    for ack in acknowledgements:
        assert json.loads(ack.data) == dict(
            query_id=1, attribute_preload_done=True, ready=not load_fails)


def test_plain_active_query_does_not_queue_attribute_loader():
    """A vocabulary notice without attributes leaves the worker idle."""
    submitted = []
    detector = SimpleNamespace(
        active_query_id=None, verifier=object(), verification_partition='P0',
        schedule_attribute_preload=submitted.append)
    payload = dict(category='chair', query_id=1, preload_only=True)
    message = SimpleNamespace(data=json.dumps(payload))
    Detector.active_query(detector, message)
    assert not submitted


def test_verify_wait_budget_starts_after_current_preload_ack():
    """The loading interval cannot consume the six-frame request budget."""
    published, events = [], []
    ctx = dict(settle_start=3., request_id='7:1', query_id=4, instance_id=7,
               category='chair', centroid=[1., 0., 0.], aabb=[[0.] * 3, [1.] * 3])
    manager = SimpleNamespace(
        state='VERIFY_LOOK', query_id=4, verification=ctx, attribute_preload_pending=True,
        time=lambda: 7., verify_requests=SimpleNamespace(publish=published.append),
        emit=lambda reason, **details: events.append((reason, details)))

    def set_state(state, reason, **details):
        manager.state = state

    manager.set_state = set_state
    for query_id in (3, 4):
        payload = dict(query_id=query_id, attribute_preload_done=True, ready=True)
        TaskManager.verify_look(manager)
        assert not published and 'request_stamp' not in ctx
        TaskManager.active_query_ack(manager, SimpleNamespace(data=json.dumps(payload)))
    TaskManager.verify_look(manager)
    assert manager.state == 'VERIFY_WAIT'
    assert ctx['request_stamp'] == 7.
    assert len(published) == 1
    assert events == [('attribute_preload_done', dict(query_id=4, ready=True))]


@pytest.mark.parametrize('query,target_class,partition,error', [
    ('ball', 'ball', 'P1', 'Case expects accepted, OVN gives unsupported'),
    ('chair', 'table', 'P0', 'target_class to match query category'),
    ('wooden chair', 'chair', 'P0', 'does not support material/style GT'),
    ('modern chair', 'chair', 'P0', 'does not support material/style GT'),
])
def test_benchmark_rejects_incompatible_strict_cases(
        tmp_path, monkeypatch, query, target_class, partition, error):
    worlds = tmp_path / 'worlds'
    worlds.mkdir()
    (worlds / 'test.world').write_text(
        '<sdf><world><model name="target"><pose>0 0 0 0 0 0</pose>'
        '<include><uri>model://target</uri></include></model></world></sdf>')
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory',
                        lambda _: str(tmp_path))
    manifest = dict(
        schema_version=1, scenario_id='test', query_backend='ovn', world_package='world_package',
        world_file='test.world', gt_frame='world', gt_reference='sdf_top_level_model_origin',
        robot_starts=[dict(id='start', pose=[0., 0., 0.], spawn_height_m=.3)],
        targets=[dict(id='target', gazebo_model='target', asset='model://target',
                      pose=[0.] * 6, **{'class': target_class})],
        cases=[dict(id='case', start='start', expected='navigation_success', query=query,
                    target_class=target_class, verify_policy='static',
                    verification_partition=partition)])
    path = tmp_path / 'manifest.yaml'
    path.write_text(yaml.safe_dump(manifest))
    with pytest.raises(ValueError, match=error):
        _load_case(path, 'case')

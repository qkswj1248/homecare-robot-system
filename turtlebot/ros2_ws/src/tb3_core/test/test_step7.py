"""Step 7 단위 시험: SQLite 재전송 큐(Outbox), 서버 끊김·ACK 유실·로봇 재시작·서버 재시작 (Mock 서버 장애 주입).

    cd ros2_ws/src/tb3_core && python -m pytest -q test
"""
import importlib.util
import json
import os
import threading
import time
from http.server import ThreadingHTTPServer

import pytest

from tb3_core.captures import CaptureUploader
from tb3_core.events import EventSender, Incident
from tb3_core.heartbeat import HeartbeatBuilder
from tb3_core.outbox import Outbox

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))


def _load_mock(state_file=None):
    spec = importlib.util.spec_from_file_location('mock_server_s7', os.path.join(ROOT, 'mock_server', 'mock_server.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    m.ARGS = type('A', (), {'token': 'dev-token', 'delay': 0.0, 'log': None, 'capture_dir': None, 'quiet': 0,
                            'state_file': state_file})()
    m.log = lambda msg: None
    m.load_state(state_file)
    srv = ThreadingHTTPServer(('127.0.0.1', 0), m.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return m, srv, f'http://127.0.0.1:{srv.server_address[1]}'


@pytest.fixture
def mock():
    m, srv, base = _load_mock()
    yield m, base
    srv.shutdown()


def _wait(cond, sec=10.0):
    t = time.monotonic()
    while time.monotonic() - t < sec:
        if cond():
            return True
        time.sleep(0.05)
    return False


def _incident(n=1):
    return Incident(f'evt-20261213-{n:04d}', 'simulation', 'tb3-01', 'home-01')


def _ev(inc, type_='emergency_started'):
    return inc.event(type_, severity='suspected', abnormal_type='fall_suspected', mode='emergency',
                     pose=(0.0, 0.0, 0.0), room='living', target=(1.0, 0.0))


def _mids(m):
    return [r['body']['message_id'] for r in m.S.event_log]


# ---------------------------------------------------------------- Outbox
def test_outbox_persists_order_and_done(tmp_path):
    p = str(tmp_path / 'q.db')
    b = Outbox(p)
    assert b.put('event', 'a-01', '{"n":1}') and b.put('event', 'a-02', '{"n":2}')
    assert not b.put('event', 'a-01', '{"n":1}')                    # 같은 key 는 한 번만
    b.put('capture', 'c1', '{}', b'\xff\xd8', gate='a-01')
    b.close()
    b = Outbox(p)                                                    # 프로세스 재시작
    assert b.keys('event') == ['a-01', 'a-02'] and b.count('capture') == 1
    assert b.peek('event').key == 'a-01'
    b.remove('a-01')
    assert b.peek('event').key == 'a-02' and b.done_status('a-01') == 'acked'
    row = b.peek('capture')
    assert row.blob == b'\xff\xd8' and row.gate == 'a-01'
    b.tried('c1', next_try=time.time() + 60)                         # 보관: 60초 뒤에 다시
    assert b.peek('capture') is None and b.count('capture') == 1
    b.wake('capture')
    assert b.peek('capture').key == 'c1'


def test_outbox_prunes_old(tmp_path):
    t = {'now': 1000.0}
    b = Outbox(str(tmp_path / 'q.db'), max_age_sec=100, clock=lambda: t['now'])
    b.put('event', 'old-01', '{}')
    t['now'] = 1200.0
    b.put('event', 'new-01', '{}')
    assert b.prune() == ['old-01']
    assert b.keys('event') == ['new-01'] and b.done_status('old-01') == 'expired'


# ---------------------------------------------------------------- 끊김
def test_events_survive_server_down_in_order_once(mock):
    m, base = mock
    m.set_fault({'mode': 'refuse', 'sec': 2.5, 'paths': ['events']})
    s = EventSender(base + '/api/robot/events', 'dev-token', Outbox(':memory:'), timeout_sec=1.0, backoff_max=1.0)
    inc = _incident()
    bodies = [_ev(inc), _ev(inc, 'arrived'), _ev(inc, 'person_found')]
    for b in bodies:
        s.enqueue(b)
    time.sleep(1.5)
    assert m.S.events == 0 and s.pending() == 3                      # 끊긴 동안 큐에 남음
    assert _wait(lambda: s.pending() == 0, 10.0)
    assert _mids(m) == [b['message_id'] for b in bodies]             # 순서대로, 빠짐없이
    assert m.S.duplicates['events'] == 0
    s.close()


def test_ack_lost_resend_is_not_duplicated(mock):
    m, base = mock
    m.set_fault({'mode': 'ack_lost', 'sec': 0.8, 'paths': ['events']})
    s = EventSender(base + '/api/robot/events', 'dev-token', Outbox(':memory:'), timeout_sec=1.0, backoff_max=0.5)
    b = _ev(_incident())
    s.enqueue(b)
    assert _wait(lambda: s.is_acked(b['message_id']))
    assert _mids(m) == [b['message_id']]                             # 서버는 한 번만 저장
    assert m.S.duplicates['events'] >= 1                             # 로봇은 ACK 를 못 받아 다시 보냄
    s.close()


def test_robot_restart_resends_queue_with_new_boot_id(mock, tmp_path):
    m, base = mock
    db = str(tmp_path / 'outbox.db')
    m.set_fault({'mode': '503', 'sec': 60, 'paths': ['events']})
    box = Outbox(db)
    s = EventSender(base + '/api/robot/events', 'dev-token', box, timeout_sec=1.0, backoff_max=0.5)
    inc = _incident(7)
    bodies = [_ev(inc), _ev(inc, 'arrived')]
    for b in bodies:
        s.enqueue(b)
    assert _wait(lambda: s.stats['attempts'] >= 4)
    s.close()                                                        # 로봇 프로세스 죽음
    box.close()
    boot1 = HeartbeatBuilder('tb3-01', 'home-01').boot_id
    m.set_fault({'mode': 'none'})
    box2 = Outbox(db)                                                # 다시 켬
    s2 = EventSender(base + '/api/robot/events', 'dev-token', box2, timeout_sec=1.0)
    assert s2.stats['resent_from_disk'] == 2
    assert _wait(lambda: s2.pending() == 0)
    assert _mids(m) == [b['message_id'] for b in bodies]
    assert HeartbeatBuilder('tb3-01', 'home-01').boot_id != boot1    # 재시작마다 새 boot_id
    s2.close()


def test_server_restart_keeps_dedupe_with_state_file(tmp_path):
    st = str(tmp_path / 'mock_state.json')
    m, srv, base = _load_mock(st)
    b = _ev(_incident(3))
    assert m.handle_event(b)[0] == 200
    assert m.add_command({'command': 'end_emergency'})['command_id'] == 'cmd-001'
    srv.shutdown()
    m2, srv2, base2 = _load_mock(st)                                 # 서버 재시작
    assert m2.S.current_event == 'evt-20261213-0003'
    code, resp = m2.handle_event(b)                                  # 로봇이 같은 이벤트를 다시 보냄
    assert code == 200 and resp.get('duplicate') and len(m2.S.event_log) == 1
    # 재시작 뒤 command_id 를 이어서 발급 (cmd-001 을 또 쓰면 로봇이 이미 실행한 명령으로 보고 무시)
    assert m2.add_command({'command': 'end_emergency'})['command_id'] == 'cmd-002'
    srv2.shutdown()


def _jpeg():
    cv2 = pytest.importorskip('cv2')
    np = pytest.importorskip('numpy')
    return cv2.imencode('.jpg', np.zeros((480, 640, 3), np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


def test_kept_capture_resent_when_link_returns(mock):
    m, base = mock
    box = Outbox(':memory:')
    up = CaptureUploader(base + '/api/robot/captures', 'dev-token', lambda mid: True, box,
                         retry_window_sec=1.0, kept_retry_sec=600)
    inc = _incident(9)
    meta = {'event_id': inc.event_id, 'capture_id': 'aaaaaaaa-0000-0000-0000-000000000001', 'robot_id': 'tb3-01',
            'ts': '2026-12-13T10:00:00.000+09:00', 'seq': 1, 'total': None,
            'pose': {'x': 1.0, 'y': 0.0, 'yaw': 0.0}, 'room': 'living',
            'detection': {'detected': True, 'confidence': 0.8, 'bbox': [1, 2, 3, 4]}}
    up.enqueue(meta, _jpeg(), None)
    assert _wait(lambda: up.stats['kept'] == 1)                      # 422 (서버가 사고를 모름) → 보관
    assert up.pending() == 1
    m.handle_event(_ev(inc))                                         # 서버가 사고를 알게 됨 (이벤트 재전송 성공)
    up.wake()                                                        # EventSender.on_link 가 부르는 것
    assert _wait(lambda: up.stats['uploaded'] == 1)
    assert up.pending() == 0 and [c['capture_id'] for c in m.S.capture_log] == [meta['capture_id']]
    up.close()


def test_sender_on_link_called_after_recovery(mock):
    m, base = mock
    m.set_fault({'mode': 'refuse', 'sec': 1.5, 'paths': ['events']})
    called = []
    s = EventSender(base + '/api/robot/events', 'dev-token', Outbox(':memory:'), timeout_sec=1.0, backoff_max=0.5,
                    on_link=lambda: called.append(1))
    s.enqueue(_ev(_incident(5)))
    assert _wait(lambda: s.pending() == 0)
    assert called == [1] and s.link_ok
    s.close()


def test_mock_fault_status_reports(mock):
    m, base = mock
    m.set_fault({'mode': 'timeout', 'sec': 5, 'paths': ['heartbeat']})
    st = m.status()
    assert st['fault']['mode'] == 'timeout' and st['fault']['paths'] == ['heartbeat']
    assert json.dumps(st)                                            # JSON 직렬화 가능
    m.set_fault({'mode': 'none', 'sec': 0})
    assert m.active_fault('/api/robot/heartbeat') is None


# ---------------------------------------------------------------- 응급 중 재시작 이어 가기 (12/13 결정 10번)
def test_incident_state_survives_restart(tmp_path):
    from tb3_core.incident_store import IncidentStore
    db = str(tmp_path / 'outbox.db')
    box = Outbox(db)
    store = IncidentStore(box, max_resume_sec=3600, clock=lambda: 1000.0)
    assert store.load() is None
    snap = {'event_id': 'evt-20261213-0007', 'source': 'simulation', 'severity': 'suspected',
            'target': [1.6, -0.45], 'nn': 5, 'start_mid': 'evt-20261213-0007-01', 'capture_seq': 2,
            'photo_done': True, 'started': 900.0}
    store.save(snap)
    box.close()
    box2 = Outbox(db)                                   # 프로세스 재시작
    plan, got = IncidentStore(box2, clock=lambda: 1000.0).load()
    assert plan == 'resume' and got == snap
    IncidentStore(box2).clear()
    assert IncidentStore(box2).load() is None
    box2.close()


def test_incident_too_old_is_stale():
    from tb3_core.incident_store import IncidentStore
    box = Outbox(':memory:')
    store = IncidentStore(box, max_resume_sec=3600, clock=lambda: 10000.0)
    store.save({'event_id': 'evt-1', 'started': 10000.0 - 3700})
    assert store.load()[0] == 'stale'


def test_resumed_incident_continues_message_numbers():
    from tb3_core.events import Incident
    inc = Incident('evt-20261213-0007', 'simulation', 'tb3-01', 'home-01')
    inc.nn = 5                                          # 저장된 마지막 번호
    body = inc.event('assessment_updated', severity='suspected', abnormal_type='fall_suspected',
                     mode='emergency', pose=(0.0, 0.0, 0.0), room='living',
                     detail={'reason': 'robot_restarted'})
    assert body['message_id'] == 'evt-20261213-0007-06'

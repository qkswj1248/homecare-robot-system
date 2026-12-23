import re
from datetime import datetime, timedelta
from zoneinfo import ZoneInfo

import pytest

from tb3_core.heartbeat import CommandTracker, HeartbeatBuilder

KST = ZoneInfo('Asia/Seoul')
TS_RE = re.compile(r'^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}\+09:00$')
REQUIRED = ['robot_id', 'boot_id', 'seq', 'ts', 'mode', 'event_id', 'map_id', 'pose', 'room',
            'nav_state', 'battery', 'person', 'modules', 'command_result', 'docked', 'medication']


def build(hb, **kw):
    args = dict(mode='patrol', pose=(1.23456, -0.5, 1.5708), room='living', nav_state='moving')
    args.update(kw)
    return hb.build(**args)


def test_fields_and_format():
    hb = HeartbeatBuilder('tb3-01', 'home-01')
    b = build(hb, battery=0.8234)
    assert list(b.keys()) == REQUIRED
    assert b['seq'] == 1 and b['robot_id'] == 'tb3-01' and b['map_id'] == 'home-01'
    assert TS_RE.match(b['ts']), b['ts']
    assert b['pose'] == {'x': 1.235, 'y': -0.5, 'yaw': 1.571}
    assert b['battery'] == 0.823
    assert b['event_id'] is None
    assert b['person']['detected'] is None and b['person']['observation_quality'] == 'unavailable'
    assert b['modules'] == {m: 'unknown' for m in
                            ('camera', 'navigation', 'pose_detection', 'microphone', 'speaker')}


def test_seq_increments_and_boot_id_changes():
    a = HeartbeatBuilder('tb3-01', 'home-01')
    assert [build(a)['seq'] for _ in range(3)] == [1, 2, 3]
    b = HeartbeatBuilder('tb3-01', 'home-01')
    assert a.boot_id != b.boot_id and build(b)['seq'] == 1


def test_pose_null_makes_room_null():
    b = build(HeartbeatBuilder('tb3-01', 'home-01'), pose=None, room='living')
    assert b['pose'] is None and b['room'] is None


def test_event_id_only_in_emergency():
    hb = HeartbeatBuilder('tb3-01', 'home-01')
    assert build(hb, event_id='evt-1')['event_id'] is None
    assert build(hb, mode='emergency', event_id='evt-1')['event_id'] == 'evt-1'


def test_invalid_values():
    hb = HeartbeatBuilder('tb3-01', 'home-01')
    with pytest.raises(ValueError):
        build(hb, mode='walking')
    with pytest.raises(ValueError):
        build(hb, nav_state='done')


def future(sec=30):
    return (datetime.now(KST) + timedelta(seconds=sec)).isoformat()


def test_command_none():
    c = CommandTracker()
    assert c.on_response({'command': 'none'}) is None
    assert c.result_to_report() is None


def test_command_executes_once_and_reports_until_ack():
    calls = []
    c = CommandTracker(handlers={'end_emergency': lambda cmd: calls.append(cmd) or ('completed', None)})
    cmd = {'command_id': 'cmd-001', 'command': 'end_emergency', 'event_id': 'evt-1',
           'expires_at': future(), 'parameters': {}}
    assert c.on_response(cmd) is cmd
    assert c.on_response(cmd) is None            # 서버가 같은 명령을 다시 실어도 재실행 안 함
    assert len(calls) == 1
    want = {'command_id': 'cmd-001', 'status': 'completed', 'error': None}
    assert c.result_to_report() == want
    assert c.result_to_report() == want          # ACK 전까지 계속 보고
    c.on_response({'command': 'none', 'ack_command_id': 'cmd-999'})   # 다른 ID ACK 는 무시
    assert c.result_to_report() == want
    c.on_response({'command': 'none', 'ack_command_id': 'cmd-001'})
    assert c.result_to_report() is None


def test_expired_command_reported_failed():
    # 12/15 서버 회신: 만료 명령은 실행하지 않고 failed(expired) 로 보고 (가드보다 먼저)
    calls = []
    c = CommandTracker(handlers={'simulate_mmwave': lambda cmd: calls.append(1) or ('completed', None)},
                       guard=lambda cmd: 'busy_emergency')
    c.on_response({'command_id': 'cmd-002', 'command': 'simulate_mmwave',
                   'expires_at': '2020-01-01T00:00:00+09:00', 'parameters': {'x': 1, 'y': 2}})
    assert calls == []
    assert c.result_to_report() == {'command_id': 'cmd-002', 'status': 'failed', 'error': 'expired'}


def test_expires_at_with_z_suffix():
    c = CommandTracker()
    exp = (datetime.now(ZoneInfo('UTC')) + timedelta(seconds=30)).strftime('%Y-%m-%dT%H:%M:%SZ')
    c.on_response({'command_id': 'cmd-003', 'command': 'simulate_mmwave', 'expires_at': exp})
    assert c.result_to_report()['status'] == 'failed'     # 만료 아님 → 핸들러 없음으로 실패 보고


def test_unsupported_and_handler_error():
    c = CommandTracker(handlers={'boom': lambda cmd: 1 / 0})
    c.on_response({'command_id': 'a', 'command': 'medication_reminder', 'expires_at': future()})
    assert c.result_to_report() == {'command_id': 'a', 'status': 'failed', 'error': 'unsupported_command'}
    c.on_response({'command_id': 'b', 'command': 'boom', 'expires_at': future()})
    r = c.result_to_report()
    assert r == {'command_id': 'b', 'status': 'failed', 'error': 'internal_error'}   # 예외 내용은 로그에만


def test_error_is_cut_to_100_chars():
    c = CommandTracker(handlers={'x': lambda cmd: ('failed', 'e' * 300)})
    c.on_response({'command_id': 'c', 'command': 'x', 'expires_at': future()})
    assert len(c.result_to_report()['error']) == 100


def test_docked_field():
    """interface G절: docked 는 항상 bool (기본 false)."""
    hb = HeartbeatBuilder('tb3-01', 'home-01')
    assert build(hb)['docked'] is False
    assert hb.build(mode='idle', pose=(0.0, 0.0, 0.0), room='living', nav_state='idle', docked=True)['docked'] is True


def test_medication_field_persists_until_next_delivery():
    """interface G절: medication 은 배달 전 null, 시작 뒤 마지막 {command_id, state} 를 다음 배달까지 유지."""
    hb = HeartbeatBuilder('tb3-01', 'home-01')
    assert build(hb)['medication'] is None

    b1 = build(hb, medication={'command_id': 'cmd-010', 'state': 'delivering'})
    assert b1['medication'] == {'command_id': 'cmd-010', 'state': 'delivering'}
    # 인자를 생략해도 마지막 값을 그대로 싣는다
    assert build(hb)['medication'] == {'command_id': 'cmd-010', 'state': 'delivering'}

    b2 = build(hb, medication={'command_id': 'cmd-010', 'state': 'delivered'})
    assert b2['medication'] == {'command_id': 'cmd-010', 'state': 'delivered'}
    assert build(hb)['medication'] == {'command_id': 'cmd-010', 'state': 'delivered'}

    # 다음 배달이 시작되면 새 command_id 로 갱신
    b3 = build(hb, medication={'command_id': 'cmd-011', 'state': 'delivering'})
    assert b3['medication'] == {'command_id': 'cmd-011', 'state': 'delivering'}

    # 잘못된 형식·상태값 거부
    with pytest.raises(ValueError):
        build(hb, medication={'command_id': 'cmd-011', 'state': 'flying'})
    with pytest.raises(ValueError):
        build(hb, medication={'command_id': '', 'state': 'delivering'})


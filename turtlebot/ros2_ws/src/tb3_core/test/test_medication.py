"""복약 배달 상태기계(tb3_core.medication) 단위 테스트 (ROS 불필요)."""
from __future__ import annotations

import math

import pytest

from tb3_core.medication import MEDICATION_STATES, MedicationConfig, MedicationFlow

SPOT = (-0.6, 0.6)


def _pick(target, dist, n, avoid=()):
    """대상 좌표 남쪽(-y)으로 dist 떨어진 점부터 후보 n개를 돌려준다."""
    tx, ty = target
    out = [
        (tx, ty - dist, math.pi / 2),
        (tx + dist, ty, math.pi),
        (tx + dist * 0.7071, ty - dist * 0.7071, 3 * math.pi / 4),
    ]
    return out[:n]


class Sim:
    """0.2초 주기로 MedicationFlow 를 돌리는 간단한 시뮬레이터."""

    def __init__(self, flow: MedicationFlow, *, pick=_pick) -> None:
        self.f = flow
        self.pick = pick
        self.t = 0.0
        self.yaw = 0.0
        self.nav = 'idle'
        self.acts: list[tuple] = []

    def tick(self, *, obs=None, detected=None, nav_override=None, spin_done=False) -> list[tuple]:
        nav_in = self.nav if nav_override is None else nav_override
        a = self.f.step(
            self.t,
            nav_state=nav_in,
            obs=obs,
            detected=detected,
            pose=(-0.6, -0.1, self.yaw),
            pick=self.pick,
            spin_done=spin_done,
        )
        for act in a:
            if act[0] == 'go_to':
                self.nav = 'moving'
            elif act[0] == 'spin':
                self.yaw += act[1] * 0.2
        if not any(x[0] == 'go_to' for x in a) and self.nav == 'moving' and nav_override is None:
            self.nav = 'arrived'
        self.acts.extend(a)
        self.t = round(self.t + 0.2, 4)
        return a

    def run(self, sec: float, **kw) -> list[tuple]:
        out: list[tuple] = []
        for _ in range(int(round(sec / 0.2))):
            out.extend(self.tick(**kw))
        return out


def test_normal_delivery_wait_15s_then_done():
    """접수 → 독 이탈 → 0.7m 앞 이동 → 사람 확인 → 음성('say') 및 delivered → 15초 대기 → done."""
    f = MedicationFlow('cmd-101', SPOT, wait_undock=True)
    assert f.state in MEDICATION_STATES and f.state == 'delivering'
    assert f.to_heartbeat() == {'command_id': 'cmd-101', 'state': 'delivering'}
    sim = Sim(f)

    # 독 이탈 중에는 아무 행동도 내지 않고 delivering 유지
    assert sim.run(2.0, detected=True) == []
    assert f.phase == 'undocking' and f.state == 'delivering' and not f.done

    # 독 이탈 완료 → 다음 tick 에 0.7m 앞 접근점으로 go_to
    f.on_undocked()
    a0 = sim.tick()
    assert a0 == [('go_to', -0.6, pytest.approx(-0.1), pytest.approx(math.pi / 2))]
    assert f.phase == 'approaching'

    # 이동 중 1 tick → 다음 tick 도착(arrived) → looking 진입
    person = {'detected': True, 'confidence': 0.85, 'posture': 'standing'}
    assert sim.tick(obs=person) == [] and f.phase == 'approaching'
    a_arrive = sim.tick(obs=person)               # arrived → looking 진입 (look_start 기록)
    assert a_arrive == [] and f.phase == 'looking'
    # 도착 직후 settle_sec(1.5초) 미만(1.4초) 동안은 사람이 보여도 확정 보류
    assert sim.run(1.4, obs=person) == []         # 경과 0.2~1.4s < 1.5s
    assert f.state == 'delivering'

    # 1.6s, 1.8s, 2.0s 연속 found_frames(3 tick) 검출 → say + delivered + 15초 대기 진입
    a_found = sim.run(0.6, obs=person)
    assert [x[0] for x in a_found] == ['say']
    assert a_found[0][1] == f.cfg.voice_clip == 'med_reminder'
    assert f.state == 'delivered'
    assert f.phase == 'waiting'
    assert not f.done
    say_t = sim.t - 0.2                           # say 가 나온 tick 시각

    # 14.8초까지는 아직 대기 중(done 아님), 사람이 사라져도 delivered 유지
    assert sim.run(14.8, obs={'detected': False}) == []
    assert not f.done and f.state == 'delivered'

    # 정확히 15.0초 경과 시 ('done',) 반환하고 종료
    a_done = sim.tick(obs={'detected': False})
    assert a_done == [('done',)]
    assert f.done and f.state == 'delivered'
    assert sim.t - 0.2 - say_t == pytest.approx(15.0)
    # 종료 후에는 추가 tick 에도 빈 목록, heartbeat 값은 유지
    assert sim.run(2.0) == []
    assert f.to_heartbeat() == {'command_id': 'cmd-101', 'state': 'delivered'}


def test_person_not_seen_after_single_360_spin():
    """정면에 사람이 없으면 제자리 360° 한 번 돌고 그래도 없으면 person_not_seen 으로 복귀한다."""
    cfg = MedicationConfig(settle_sec=1.0, look_sec=2.0, spin_speed=1.0)
    f = MedicationFlow('cmd-102', SPOT, cfg=cfg)
    sim = Sim(f)
    empty = {'detected': False, 'confidence': None, 'frame_conf': 0.0}

    sim.run(20.0, obs=empty)
    kinds = [a[0] for a in sim.acts]
    assert kinds[0] == 'go_to'
    assert 'spin' in kinds
    assert 'say' not in kinds
    # 회전이 끝나면 stop 뒤 done 으로 끝나고 응급 이벤트 없이 person_not_seen
    assert kinds[-2:] == ['stop', 'done']
    assert not any(a[0] == 'event' for a in sim.acts)
    assert f.spun is True
    assert f.spin_yaw >= 2.0 * math.pi - 1e-9
    assert f.done and f.state == 'person_not_seen'
    assert f.to_heartbeat() == {'command_id': 'cmd-102', 'state': 'person_not_seen'}


def test_spin_done_flag_and_timeout_fallback():
    """pose 없이도 spin_done=True 또는 회전 시간 상한으로 360° 탐색을 마친다."""
    cfg = MedicationConfig(settle_sec=0.4, look_sec=0.6, spin_speed=1.0, spin_timeout_factor=1.5)

    # 1) spin_done 입력으로 종료
    f1 = MedicationFlow('cmd-103a', SPOT, cfg=cfg)
    f1.step(0.0, nav_state='idle', pick=_pick)
    f1.step(0.2, nav_state='arrived')
    assert f1.step(1.2, nav_state='arrived', detected=False) == [('spin', 1.0)]
    assert f1.phase == 'spinning'
    assert f1.step(1.4, nav_state='arrived', detected=False, spin_done=True) == [('stop',), ('done',)]
    assert f1.done and f1.state == 'person_not_seen'

    # 2) pose=None 인 채 시간 상한(2π / 1.0 * 1.5 ≈ 9.42s) 경과로 종료
    f2 = MedicationFlow('cmd-103b', SPOT, cfg=cfg)
    f2.step(0.0, nav_state='idle', pick=_pick)
    f2.step(0.2, nav_state='arrived')
    assert f2.step(1.2, nav_state='arrived', detected=False, pose=None) == [('spin', 1.0)]
    assert f2.step(5.0, nav_state='arrived', detected=False, pose=None) == [('spin', 1.0)]
    assert f2.step(11.0, nav_state='arrived', detected=False, pose=None) == [('stop',), ('done',)]
    assert f2.done and f2.state == 'person_not_seen'


def test_person_found_mid_spin_stops_and_delivers():
    """정면에선 안 보였지만 360° 회전 도중 사람이 화면에 들어오면 멈춰 확인 후 delivered 한다."""
    cfg = MedicationConfig(settle_sec=0.6, look_sec=1.0, spin_speed=0.8, wait_sec=5.0)
    f = MedicationFlow('cmd-104', SPOT, cfg=cfg)
    sim = Sim(f)
    empty = {'detected': False, 'frame_conf': 0.0}

    # 도착 후 settle + look(1.6초) 경과 → spinning 진입
    while f.phase != 'spinning':
        sim.tick(obs=empty)
    assert sim.acts[-1] == ('spin', 0.8)

    # 조금 돈 뒤 화면에 사람이 들어옴 → 즉시 stop 하고 looking 전환
    sim.run(0.6, obs=empty)
    a_stop = sim.tick(obs={'detected': False, 'frame_conf': 0.72})
    assert a_stop == [('stop',)] and f.phase == 'looking'

    # 정지 후 연속 검출 → say + delivered → wait_sec 대기 후 done
    sim.run(2.0, obs={'detected': True, 'confidence': 0.80, 'frame_conf': 0.80})
    assert f.state == 'delivered' and f.phase == 'waiting'
    assert any(a[0] == 'say' for a in sim.acts)
    sim.run(5.2, obs=empty)
    assert f.done and f.state == 'delivered'


def test_false_flicker_during_spin_does_not_spin_twice():
    """회전 중 1프레임 오검출로 멈췄으나 사람이 없으면 다시 돌지 않고 person_not_seen 으로 끝낸다."""
    cfg = MedicationConfig(settle_sec=0.4, look_sec=0.8, spin_speed=0.8)
    f = MedicationFlow('cmd-105', SPOT, cfg=cfg)
    sim = Sim(f)
    empty = {'detected': False, 'frame_conf': 0.0}

    while f.phase != 'spinning':
        sim.tick(obs=empty)
    assert sim.tick(obs={'detected': False, 'frame_conf': 0.70}) == [('stop',)]
    assert f.phase == 'looking' and f.spun is True

    sim.run(2.0, obs=empty)
    assert f.done and f.state == 'person_not_seen'


def test_nav_failure_retries_candidates_then_aborts():
    """첫 접근점 주행 실패 시 다음 후보를 시도하고, 모든 후보가 실패하면 aborted 된다."""
    # 1) 첫 후보 실패 → 두 번째 후보 도착 → 정상 배달
    f_ok = MedicationFlow('cmd-106a', SPOT, cfg=MedicationConfig(settle_sec=0.4, wait_sec=1.0))
    g1 = f_ok.step(0.0, nav_state='idle', pick=_pick)
    assert g1[0][0] == 'go_to' and f_ok.tries == 1
    g2 = f_ok.step(1.0, nav_state='failed', pick=_pick)
    assert g2[0][0] == 'go_to' and g2 != g1 and f_ok.tries == 2 and f_ok.state == 'delivering'
    f_ok.step(2.0, nav_state='arrived')
    for dt in (2.4, 2.6, 2.8):
        f_ok.step(dt, nav_state='arrived', detected=True)
    assert f_ok.state == 'delivered'

    # 2) 후보 3곳 모두 실패 → aborted + done
    f_fail = MedicationFlow('cmd-106b', SPOT, cfg=MedicationConfig(max_approach_tries=3))
    assert f_fail.step(0.0, nav_state='idle', pick=_pick)[0][0] == 'go_to'
    assert f_fail.step(1.0, nav_state='failed', pick=_pick)[0][0] == 'go_to'
    assert f_fail.step(2.0, nav_state='failed', pick=_pick)[0][0] == 'go_to'
    end = f_fail.step(3.0, nav_state='failed', pick=_pick)
    assert end == [('done',)]
    assert f_fail.done and f_fail.state == 'aborted' and f_fail.reason == 'nav_failed'

    # 3) pick 후보가 빈 목록(costmap 미수신 등)일 때 대상 좌표 1회 시도 후 실패하면 aborted
    f_empty = MedicationFlow('cmd-106c', SPOT)
    assert f_empty.step(0.0, nav_state='idle', pick=lambda *a: []) == [('go_to', SPOT[0], SPOT[1], None)]
    assert f_empty.step(1.0, nav_state='failed') == [('done',)]
    assert f_empty.done and f_empty.state == 'aborted'


def test_emergency_abort_before_and_after_delivered():
    """delivering 중 응급 인터럽트는 aborted, delivered 확정 뒤에는 응급이 나도 delivered 를 유지한다."""
    # 1) 독 이탈 중 인터럽트 → aborted
    f_undock = MedicationFlow('cmd-107a', SPOT, wait_undock=True)
    assert f_undock.abort('emergency') == []
    assert f_undock.done and f_undock.state == 'aborted'
    f_undock.on_undocked()                        # 뒤늦게 콜백이 와도 다시 살아나지 않음
    assert f_undock.done and f_undock.state == 'aborted'

    # 2) 이동 중 인터럽트 → aborted
    f_move = MedicationFlow('cmd-107b', SPOT)
    f_move.step(0.0, nav_state='idle', pick=_pick)
    assert f_move.abort('emergency') == []
    assert f_move.done and f_move.state == 'aborted'

    # 3) 360° 회전 중 인터럽트 → 회전 멈춤 ('stop',) 반환 + aborted
    cfg = MedicationConfig(settle_sec=0.2, look_sec=0.4)
    f_spin = MedicationFlow('cmd-107c', SPOT, cfg=cfg)
    sim_spin = Sim(f_spin)
    while f_spin.phase != 'spinning':
        sim_spin.tick(detected=False)
    assert f_spin.abort('emergency') == [('stop',)]
    assert f_spin.done and f_spin.state == 'aborted'

    # 4) 음성 재생(delivered) 후 15초 대기 중 응급 인터럽트 → 대기는 즉시 끝나지만 state 는 'delivered' 유지!
    f_wait = MedicationFlow('cmd-107d', SPOT, cfg=MedicationConfig(settle_sec=0.2, wait_sec=15.0))
    sim_wait = Sim(f_wait)
    while f_wait.state != 'delivered':
        sim_wait.tick(detected=True)
    assert f_wait.phase == 'waiting' and not f_wait.done
    sim_wait.run(3.0, detected=True)              # 15초 중 3초만 지난 시점에 응급 발생
    assert f_wait.abort('emergency') == []
    assert f_wait.done
    assert f_wait.state == 'delivered'            # aborted 로 덮어쓰지 않음
    assert f_wait.to_heartbeat() == {'command_id': 'cmd-107d', 'state': 'delivered'}

    # 5) 15초 대기까지 끝난 뒤(독 복귀 중) 응급 인터럽트 → 역시 'delivered' 유지
    f_done = MedicationFlow('cmd-107e', SPOT, cfg=MedicationConfig(settle_sec=0.2, wait_sec=1.0))
    sim_done = Sim(f_done)
    sim_done.run(5.0, detected=True)
    assert f_done.done and f_done.state == 'delivered'
    assert f_done.abort('emergency') == []
    assert f_done.state == 'delivered'


def test_deliver_medication_command_guards_and_approach_geometry():
    """deliver_medication 명령 가드(not_docked/busy_emergency)와 med_spot 0.7m 접근점을 검증한다."""
    from datetime import datetime, timedelta
    from zoneinfo import ZoneInfo

    from tb3_core.geometry import approach_candidates
    from tb3_core.heartbeat import COMPLETED, FAILED, CommandTracker, HeartbeatBuilder

    kst = ZoneInfo('Asia/Seoul')
    exp = (datetime.now(kst) + timedelta(seconds=30)).isoformat()
    med_spot = (-0.6, 0.6)

    # 거실(-1.0..0.8, -1.0..1.0) 벽 여유 0.25m 를 만족하는 0.7m 접근점이 독 앞(-0.40, -0.45) 근처에서 선택됨
    def ok_fn(x, y, m=0.25):
        return -1.0 + m <= x <= 0.8 - m and -1.0 + m <= y <= 1.0 - m

    cands = approach_candidates(med_spot, (-0.40, -0.45), 0.7, 3, cost_fn=lambda x, y: 0, ok_fn=ok_fn)
    assert len(cands) >= 2
    gx, gy, gyaw = cands[0]
    assert math.hypot(gx - med_spot[0], gy - med_spot[1]) == pytest.approx(0.7, abs=1e-6)
    assert ok_fn(gx, gy)
    # 도착 yaw 는 med_spot 을 정면으로 바라봄
    assert gyaw == pytest.approx(math.atan2(med_spot[1] - gy, med_spot[0] - gx))

    # 로봇 노드의 명령 가드·핸들러 동작 계약 확인
    st = {'mode': 'idle', 'docked': False, 'med': None}

    def guard(command):
        if st['mode'] == 'emergency' and command != 'end_emergency':
            return 'busy_emergency'
        return None

    def handle_deliver(resp):
        if not st['docked']:
            return FAILED, 'not_docked'
        st['med'] = MedicationFlow(resp['command_id'], med_spot, wait_undock=True)
        st['docked'] = False
        return COMPLETED, None

    def handle_emergency(resp):
        if st['med'] is not None:
            st['med'].abort('emergency')
        st['mode'] = 'emergency'
        return COMPLETED, None

    tracker = CommandTracker(
        handlers={'deliver_medication': handle_deliver, 'check_resident': handle_emergency},
        guard=guard,
    )
    hb = HeartbeatBuilder('tb3-01', 'home-01')

    # 1) 독 정차가 아닐 때 → failed(not_docked), medication 은 여전히 null
    tracker.on_response({'command_id': 'cmd-201', 'command': 'deliver_medication', 'expires_at': exp})
    assert tracker.result_to_report() == {'command_id': 'cmd-201', 'status': 'failed', 'error': 'not_docked'}
    assert st['med'] is None

    # 2) 응급 중일 때 → failed(busy_emergency)
    st['mode'] = 'emergency'
    st['docked'] = True
    tracker.on_response({'command_id': 'cmd-202', 'command': 'deliver_medication', 'expires_at': exp})
    assert tracker.result_to_report() == {'command_id': 'cmd-202', 'status': 'failed', 'error': 'busy_emergency'}

    # 3) 평시(mode=idle) + 독 정차(docked=True) → 즉시 completed, mode=idle 유지, heartbeat medication=delivering
    st['mode'] = 'idle'
    st['docked'] = True
    tracker.on_response({'command_id': 'cmd-203', 'command': 'deliver_medication', 'expires_at': exp})
    assert tracker.result_to_report() == {'command_id': 'cmd-203', 'status': 'completed', 'error': None}
    b = hb.build(mode=st['mode'], pose=(-0.4, -0.45, 1.57), room='living', nav_state='moving',
                 docked=st['docked'], medication=st['med'].to_heartbeat())
    assert b['mode'] == 'idle' and b['docked'] is False
    assert b['medication'] == {'command_id': 'cmd-203', 'state': 'delivering'}

    # 4) 배달(전달 전) 중 응급 명령(check_resident) 수신 → medication 은 aborted, mode=emergency
    tracker.on_response({'command_id': 'cmd-204', 'command': 'check_resident', 'expires_at': exp})
    b2 = hb.build(mode=st['mode'], pose=(-0.4, -0.2, 1.57), room='living', nav_state='moving',
                  event_id='evt-20261214-0001', docked=st['docked'], medication=st['med'].to_heartbeat())
    assert b2['mode'] == 'emergency'
    assert b2['medication'] == {'command_id': 'cmd-203', 'state': 'aborted'}


def test_mock_server_deliver_medication_and_status():
    """Mock 서버에 deliver_medication 명령 주입 후 heartbeat 응답·/mock/status 의 docked·medication 표시를 검증한다."""
    from http.server import ThreadingHTTPServer
    import importlib.util
    import json
    import os
    import threading
    import urllib.error
    import urllib.request

    from tb3_core.heartbeat import HeartbeatBuilder

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
    spec = importlib.util.spec_from_file_location('mock_server_med', os.path.join(root, 'mock_server', 'mock_server.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    logs: list[str] = []
    m.ARGS = type('A', (), {'token': 'dev-token', 'delay': 0.0, 'log': None, 'capture_dir': None,
                            'quiet': 30, 'state_file': None})()
    m.log = logs.append
    srv = ThreadingHTTPServer(('127.0.0.1', 0), m.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{srv.server_address[1]}'

    def req(path, body=None, auth=False):
        headers = {'Content-Type': 'application/json'}
        if auth:
            headers['Authorization'] = 'Bearer dev-token'
        r = urllib.request.Request(
            base + path,
            data=None if body is None else json.dumps(body).encode(),
            headers=headers,
            method='GET' if body is None else 'POST',
        )
        with urllib.request.urlopen(r, timeout=3) as resp:
            return json.loads(resp.read())

    try:
        hb = HeartbeatBuilder('tb3-01', 'home-01')
        # 1) 독 정차 heartbeat → /mock/status 에 docked=True, medication=None
        r0 = req('/api/robot/heartbeat', hb.build(mode='idle', pose=(-0.4, -1.0, -1.57), room='living',
                                                  nav_state='idle', docked=True), auth=True)
        assert r0['command'] == 'none'
        st0 = req('/mock/status')
        assert st0['docked'] is True and st0['medication'] is None

        # 2) /mock/command 로 deliver_medication 주입 → 다음 heartbeat 응답에 실려 옴
        c = req('/mock/command', {'command': 'deliver_medication', 'ttl': 30})
        cid = c['command_id']
        r1 = req('/api/robot/heartbeat', hb.build(mode='idle', pose=(-0.4, -1.0, -1.57), room='living',
                                                  nav_state='idle', docked=True), auth=True)
        assert r1['command'] == 'deliver_medication' and r1['command_id'] == cid

        # 3) 접수 결과 + delivering → delivered 변화 보고
        r2 = req('/api/robot/heartbeat', hb.build(
            mode='idle', pose=(-0.4, -0.5, -1.57), room='living', nav_state='moving',
            command_result={'command_id': cid, 'status': 'completed', 'error': None},
            docked=False, medication={'command_id': cid, 'state': 'delivering'}), auth=True)
        assert r2.get('ack_command_id') == cid
        st1 = req('/mock/status')
        assert st1['docked'] is False
        assert st1['medication'] == {'command_id': cid, 'state': 'delivering'}

        # 같은 상태 반복 뒤 delivered 로 바뀔 때 상태 변경 로그가 정확히 1회씩 찍힘
        req('/api/robot/heartbeat', hb.build(mode='idle', pose=(-0.42, -0.08, 1.83), room='living',
                                             nav_state='arrived', docked=False), auth=True)
        req('/api/robot/heartbeat', hb.build(mode='idle', pose=(-0.42, -0.08, 1.83), room='living',
                                             nav_state='arrived', docked=False,
                                             medication={'command_id': cid, 'state': 'delivered'}), auth=True)
        st2 = req('/mock/status')
        assert st2['medication'] == {'command_id': cid, 'state': 'delivered'}
        med_logs = [ln for ln in logs if ln.startswith('복약 상태 변경:')]
        assert med_logs == [f'복약 상태 변경: {cid} → delivering', f'복약 상태 변경: {cid} → delivered']

        # 4) 잘못된 medication.state 는 400 거절
        bad = hb.build(mode='idle', pose=(0.0, 0.0, 0.0), room='living', nav_state='idle')
        bad['medication'] = {'command_id': cid, 'state': 'bad_state'}
        with pytest.raises(urllib.error.HTTPError) as exc:
            req('/api/robot/heartbeat', bad, auth=True)
        assert exc.value.code == 400
    finally:
        srv.shutdown()



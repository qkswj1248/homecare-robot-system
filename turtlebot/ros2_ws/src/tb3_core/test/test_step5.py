import json
import math
import re
import threading
from datetime import datetime, timedelta
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from zoneinfo import ZoneInfo

import pytest

from tb3_core.outbox import Outbox
from tb3_core.events import EventIdGen, EventSender, Incident
from tb3_core.geometry import GroundProjector, point_toward, side_views
from tb3_core.heartbeat import CommandTracker
from tb3_core.policy import Finding, PolicyConfig, decide

KST = ZoneInfo('Asia/Seoul')


# ---------------------------------------------------------------- event_id / 이벤트 JSON
def test_event_id_format_and_persistence(tmp_path):
    path = str(tmp_path / 'ids.json')
    a, b = EventIdGen(path).new(), EventIdGen(path).new()          # 다른 인스턴스 = 재시작
    today = datetime.now(KST).strftime('%Y%m%d')
    assert a == f'evt-{today}-0001' and b == f'evt-{today}-0002'


def test_event_id_resets_next_day(tmp_path):
    path = tmp_path / 'ids.json'
    path.write_text(json.dumps({'date': '20000101', 'n': 57}))
    assert EventIdGen(str(path)).new().endswith('-0001')


def test_incident_message_ids_and_fields():
    inc = Incident('evt-20261212-0003', 'simulation', 'tb3-01', 'home-01')
    e1 = inc.event('emergency_started', severity='suspected', abnormal_type='fall_suspected', mode='emergency',
                   pose=(0.1, 0.2, 0.3), room='living', target=(1.4, -0.3))
    e2 = inc.event('emergency_ended', severity='suspected', abnormal_type='fall_suspected', mode='patrol',
                   pose=None, room='living')
    assert e1['message_id'] == 'evt-20261212-0003-01' and e2['message_id'] == 'evt-20261212-0003-02'
    assert e1['evidence'] is None and e1['target'] == {'x': 1.4, 'y': -0.3}
    assert re.match(r'^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d\.\d{3}\+09:00$', e1['ts'])
    assert e2['room'] is None                       # pose 없으면 room 도 null
    for k in ('event_id', 'message_id', 'robot_id', 'ts', 'type', 'source', 'severity', 'abnormal_type',
              'mode', 'map_id', 'pose', 'room', 'target', 'evidence', 'detail'):
        assert k in e1


def test_robot_camera_start_requires_evidence():
    inc = Incident('evt-20261212-0004', 'robot_camera', 'tb3-01', 'home-01')
    with pytest.raises(ValueError):
        inc.event('emergency_started', severity='emergency', abnormal_type='fall_suspected', mode='emergency',
                  pose=None, room=None)


# ---------------------------------------------------------------- 이벤트 전송 (가짜 서버)
class _Srv:
    def __init__(self, codes):
        self.codes = list(codes)      # 응답 코드 차례로, 다 쓰면 200
        self.got = []
        srv = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                code = srv.codes.pop(0) if srv.codes else 200
                srv.got.append((body['message_id'], code))
                self.send_response(code)
                self.send_header('Content-Length', '2')
                self.end_headers()
                self.wfile.write(b'{}')
        self.httpd = ThreadingHTTPServer(('127.0.0.1', 0), H)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.url = f'http://127.0.0.1:{self.httpd.server_port}/api/robot/events'


def _wait(cond, sec=8.0):
    import time
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def _ev(i):
    return {'message_id': f'evt-x-{i:02d}', 'type': 'emergency_started'}


def test_sender_retries_5xx_and_keeps_order():
    srv = _Srv([503, 500])
    s = EventSender(srv.url, 't', Outbox(':memory:'), timeout_sec=1.0)
    s.enqueue(_ev(1))
    s.enqueue(_ev(2))
    assert _wait(lambda: s.is_acked('evt-x-02'))
    assert [m for m, c in srv.got] == ['evt-x-01'] * 3 + ['evt-x-02']   # 01 이 끝나야 02
    s.close()
    srv.httpd.shutdown()


def test_sender_drops_409_without_retry():
    srv = _Srv([409])
    s = EventSender(srv.url, 't', Outbox(':memory:'), timeout_sec=1.0)
    s.enqueue(_ev(1))
    s.enqueue(_ev(2))
    assert _wait(lambda: s.is_acked('evt-x-02'))
    assert not s.is_acked('evt-x-01') and s.stats['dropped'] == 1
    assert [m for m, c in srv.got].count('evt-x-01') == 1
    s.close()
    srv.httpd.shutdown()


def test_sender_drops_rest_of_incident_when_start_rejected():
    # 12/15: 시작 이벤트가 400 이면 같은 사고의 뒤 이벤트는 보내지 않고 버리고, 다른 사고는 막히지 않는다
    srv = _Srv([400])
    s = EventSender(srv.url, 't', Outbox(':memory:'), timeout_sec=1.0)
    s.enqueue({'event_id': 'evt-a', 'message_id': 'evt-a-01', 'type': 'emergency_started'})
    s.enqueue({'event_id': 'evt-a', 'message_id': 'evt-a-02', 'type': 'arrived'})
    s.enqueue({'event_id': 'evt-b', 'message_id': 'evt-b-01', 'type': 'emergency_started'})
    assert _wait(lambda: s.is_acked('evt-b-01'))
    assert [m for m, c in srv.got] == ['evt-a-01', 'evt-b-01'] and s.stats['dropped'] == 2
    s.close()
    srv.httpd.shutdown()


def test_sender_drops_after_long_422():
    # 재시작으로 거절 기록을 잃은 경우: 같은 이벤트가 422 를 제한 시간 넘게 받으면 버리고 그 사고도 버림
    srv = _Srv([422] * 100)
    s = EventSender(srv.url, 't', Outbox(':memory:'), timeout_sec=1.0, backoff_max=0.2,
                    unknown_event_limit_sec=0.5)
    s.enqueue({'event_id': 'evt-a', 'message_id': 'evt-a-02', 'type': 'arrived'})
    s.enqueue({'event_id': 'evt-a', 'message_id': 'evt-a-03', 'type': 'person_found'})
    assert _wait(lambda: s.pending() == 0)
    assert 'evt-a-03' not in [m for m, c in srv.got] and s.stats['dropped'] == 2
    s.close()
    srv.httpd.shutdown()


# ---------------------------------------------------------------- 명령: 응급 중 거절
def _cmd(cid, command, **kw):
    return {'command_id': cid, 'command': command,
            'expires_at': (datetime.now(KST) + timedelta(seconds=30)).isoformat(), **kw}


def test_busy_emergency_guard():
    mode = {'m': 'emergency'}
    ran = []
    guard = lambda c: 'busy_emergency' if mode['m'] == 'emergency' and c != 'end_emergency' else None  # noqa: E731
    t = CommandTracker(handlers={'simulate_mmwave': lambda r: ran.append(r) or ('completed', None),
                                 'end_emergency': lambda r: ('completed', None)}, guard=guard)
    t.on_response(_cmd('c1', 'simulate_mmwave', parameters={'x': 1, 'y': 0}))
    assert t.result_to_report() == {'command_id': 'c1', 'status': 'failed', 'error': 'busy_emergency'}
    assert not ran
    t.on_response(_cmd('c2', 'end_emergency'))
    assert t.result_to_report()['status'] == 'completed'
    t.on_response(_cmd('c3', 'something_new'))          # 모르는 명령도 응급 중이면 busy
    assert t.result_to_report()['error'] == 'busy_emergency'


# ---------------------------------------------------------------- 바닥 투영
def test_ground_projection_center_and_side():
    g = GroundProjector(cam_height=0.1, cam_x=0.0, cam_y=0.0, hfov=math.radians(90))   # f = 320
    x, y = g.project(320, 240 + 64, 640, 480, (0.0, 0.0, 0.0))     # d = 0.1*320/64 = 0.5
    assert x == pytest.approx(0.5) and y == pytest.approx(0.0)
    x, y = g.project(320 + 320, 240 + 64, 640, 480, (0.0, 0.0, 0.0))   # 영상 오른쪽 끝 → 로봇 오른쪽(-y)
    assert x == pytest.approx(0.5) and y == pytest.approx(-0.5)
    x, y = g.project(320, 240 + 64, 640, 480, (1.0, 2.0, math.pi / 2))  # 로봇이 +y 를 봄
    assert x == pytest.approx(1.0) and y == pytest.approx(2.5)


def test_above_horizon_is_furniture():
    g = GroundProjector()
    p, surface = g.person_ground((100, 150, 300, 238), (640, 480), (0.0, 0.0, 0.0))   # 아래점이 수평선 위
    assert p is None and surface == 'furniture'
    p, surface = g.person_ground((100, 200, 300, 300), (640, 480), (0.0, 0.0, 0.0))
    assert p is not None and surface == 'floor'


def test_approach_and_side_views():
    px, py, yaw = point_toward((1.0, 0.0), (0.0, 0.0), 0.7)
    assert (px, py) == pytest.approx((0.3, 0.0)) and yaw == pytest.approx(0.0)
    views = side_views((1.0, 0.0), (0.0, 0.0), 0.8)
    assert views[0][:2] == pytest.approx((1.0, -0.8)) and views[1][:2] == pytest.approx((1.0, 0.8))
    assert views[0][2] == pytest.approx(math.pi / 2)            # 사람 쪽을 바라봄


# ---------------------------------------------------------------- 판단 정책
def obs(detected=True, posture='lying', lying=True, activity='stationary', frame_posture=None, conf=0.85):
    return {'detected': detected, 'candidate': detected, 'posture': posture, 'lying_confirmed': lying,
            'cand_lying_ratio': 1.0 if lying else 0.0, 'activity': activity, 'observation_quality': 'valid',
            'frame_posture': frame_posture or posture, 'frame_conf': conf}


FLOOR = ('floor', None, (1.0, 0.0))


def run(f, seq, t0=0.0, dt=0.2, cfg=None):
    """seq: [(초, obs, ground)] → 마지막 결정과 그 시각. 신고·dismiss·reposition 이 나오면 거기서 멈춤."""
    t = t0
    d = None
    for sec, o, ground in seq:
        for _ in range(int(round(sec / dt))):
            f.update(o, t, ground)
            d = decide(f.summary(t), cfg)
            if d.skill in ('report_emergency', 'dismiss', 'reposition'):
                return d, t
            t += dt
    return d, t


def test_patrol_lying_candidate_outside_zone_stops():
    f = Finding()
    f.update(obs(lying=False, posture='unknown', frame_posture='lying', conf=0.4, detected=False), 0.0, FLOOR)
    assert decide(f.summary(0.0)).skill == 'stop_and_observe'


def test_patrol_no_person_in_current_frame_continues():
    f = Finding()
    o = obs(detected=False, lying=False, posture='unknown', conf=0.0)
    o['cand_lying_ratio'] = 0.6                     # 지난 2초엔 누움 후보가 있었지만 지금은 안 보임
    f.update(o, 0.0, FLOOR)
    assert decide(f.summary(0.0)).skill == 'continue_patrol'


def test_patrol_lying_in_zone_or_furniture_continues():
    f = Finding()
    f.update(obs(), 0.0, ('floor', 'bed', (1.7, 0.6)))
    assert decide(f.summary(0.0)).skill == 'continue_patrol'
    f.update(obs(), 0.0, ('furniture', None, None))
    assert decide(f.summary(0.0)).skill == 'continue_patrol'


def test_patrol_unclear_posture_on_floor_stops_unless_box_cut():
    f = Finding()
    f.update(obs(posture='sitting', lying=False), 0.0, FLOOR)
    assert decide(f.summary(0.0)).skill == 'stop_and_observe'
    f.update(obs(posture='unknown', lying=False), 0.0, ('floor', None, (0.4, 0.0), True))   # 다리가 화면 밖
    assert decide(f.summary(0.0)).skill == 'continue_patrol'


def test_patrol_standing_person_ignored():
    f = Finding()
    f.update(obs(posture='standing', lying=False), 0.0, FLOOR)
    assert decide(f.summary(0.0)).skill == 'continue_patrol'


def test_floor_still_10s_reports_after_settle():
    f = Finding()
    f.start_observing(0.0)
    d, t = run(f, [(20.0, obs(), FLOOR)])
    assert d.skill == 'report_emergency'
    assert 12.3 <= t <= 12.8          # settle 2.5s + 관찰 10s


def test_moving_on_floor_is_not_ok_reports_suspected_after_60s():
    """12/13 결정 12번: 넘어져서 못 일어나 버둥대는 사람 → 움직임은 괜찮음의 증거가 아니다"""
    f = Finding()
    f.start_observing(0.0)
    d, t = run(f, [(6.0, obs(), FLOOR), (80.0, obs(activity='moving'), FLOOR)])
    assert d.skill == 'report_emergency' and d.severity == 'suspected'
    assert d.reason == 'lying_on_floor_cannot_get_up'
    assert 62.0 <= t <= 63.0            # settle 2.5s + 바닥 누움 60s


def test_struggling_breaks_confirmation_but_still_reports_by_elapsed():
    """버둥대면 누움 확정이 자주 끊긴다 → 확정 합계가 아니라 처음 본 뒤 지난 시간으로 60초"""
    f = Finding()
    f.start_observing(0.0)
    flick = [(1.0, obs(activity='moving'), FLOOR),
             (3.0, obs(posture='unknown', lying=False, activity='moving'), FLOOR)] * 25
    d, t = run(f, [(3.0, obs(), FLOOR)] + flick)
    assert d.skill == 'report_emergency' and d.reason == 'lying_on_floor_cannot_get_up'
    assert 62.0 <= t <= 63.0
    assert f.summary(t)['lying_floor_total'] < 30


def test_stillness_must_be_continuous_after_moving():
    f = Finding()
    f.start_observing(0.0)
    # 정지 6초 → 움직임 2초 → 정지: '10초 정지'는 움직임 뒤부터 다시 센다 (합계 아님)
    d, t = run(f, [(8.0, obs(), FLOOR), (2.0, obs(activity='moving'), FLOOR), (15.0, obs(), FLOOR)])
    assert d.skill == 'report_emergency' and d.severity == 'emergency' and d.reason == 'lying_on_floor_still'
    assert t >= 19.7


def test_posture_recovery_after_lying_dismisses():
    f = Finding()
    f.start_observing(0.0)
    d, t = run(f, [(6.0, obs(activity='moving'), FLOOR),
                   (6.0, obs(posture='sitting', lying=False, activity='moving'), FLOOR)])
    assert d.skill == 'dismiss' and d.reason == 'posture_recovered'
    assert 8.7 <= t <= 9.3              # 앉음 3초 이어짐


def test_standing_up_after_still_lying_is_recovery():
    f = Finding()
    f.start_observing(0.0)
    d, t = run(f, [(6.0, obs(), FLOOR), (6.0, obs(posture='standing', lying=False), FLOOR)])
    assert d.skill == 'dismiss' and d.reason == 'posture_recovered'


def test_sitting_from_start_is_not_recovery():
    """머리·발 쪽 시점: 처음부터 앉음으로 보이면 회복이 아니라 다시 보기"""
    f = Finding()
    f.start_observing(0.0)
    d, _ = run(f, [(10.0, obs(posture='sitting', lying=False), FLOOR)])
    assert d.skill == 'reposition'


def test_lying_seen_waits_longer_than_normal_timeout():
    f = Finding()
    f.start_observing(0.0)
    unk = obs(posture='unknown', lying=False, activity='moving')
    # 누움을 본 뒤 자세가 애매(unknown)한 채 움직임 → 30초 상한으로 자리를 뜨지 않고 80초까지 본다
    d, t = run(f, [(5.0, obs(activity='moving'), FLOOR), (100.0, unk, FLOOR)])
    assert d.skill == 'report_emergency' and d.reason == 'lying_on_floor_cannot_get_up'   # 60초가 먼저
    cfg = PolicyConfig(cannot_get_up_sec=1000.0)          # 60초 규칙을 끄면 80초 상한에서 다시 보기
    f = Finding(cfg)
    f.start_observing(0.0)
    d, t = run(f, [(5.0, obs(activity='moving'), FLOOR), (100.0, unk, FLOOR)], cfg=cfg)
    assert d.skill == 'reposition' and d.reason == 'observe_timeout_change_viewpoint'
    assert t >= 79.8


def test_others_near_recorded_in_summary():
    f = Finding()
    f.start_observing(0.0)
    o = obs(activity='moving')
    o['others_near'] = True
    run(f, [(4.0, o, FLOOR)])
    assert f.summary(4.0)['others_near'] is True


def test_lying_in_zone_dismissed_when_observing():
    f = Finding()
    f.start_observing(0.0)
    d, _ = run(f, [(5.0, obs(), ('floor', 'bed', (1.775, 0.70)))])
    assert d.skill == 'dismiss' and d.reason == 'lying_allowed_zone'


def test_unclear_posture_repositions_then_reports():
    """머리가 카메라 쪽 누움: 정면에선 sitting → 옆으로 이동 → lying 확정 → 10초 → 신고 (능동 인지)"""
    f = Finding()
    f.start_observing(0.0)
    d, t = run(f, [(10.0, obs(posture='sitting', lying=False), FLOOR)])
    assert d.skill == 'reposition'
    f.repositions += 1
    f.start_observing(t + 8.0)             # 옮겨서 다시 멈춤
    d, _ = run(f, [(15.0, obs(), FLOOR)], t0=t + 8.0)
    assert d.skill == 'report_emergency'


def test_reposition_limit_then_dismiss():
    cfg = PolicyConfig(max_repositions=2)
    f = Finding(cfg)
    for i in range(2):
        f.start_observing(i * 20.0)
        d, _ = run(f, [(10.0, obs(posture='sitting', lying=False), FLOOR)], t0=i * 20.0, cfg=cfg)
        assert d.skill == 'reposition'
        f.repositions += 1
    f.start_observing(60.0)
    d, _ = run(f, [(10.0, obs(posture='sitting', lying=False), FLOOR)], t0=60.0, cfg=cfg)
    assert d.skill == 'dismiss' and d.reason == 'not_lying_after_repositions'


def test_person_lost_repositions_then_dismissed():
    cfg = PolicyConfig(max_repositions=2)
    f = Finding(cfg)
    lost = obs(detected=False, lying=False, posture='unknown', conf=0.0)
    lost['candidate'] = False
    for i in range(2):
        f.start_observing(i * 20.0)
        d, _ = run(f, [(10.0, lost, None)], t0=i * 20.0, cfg=cfg)
        assert d.skill == 'reposition' and d.reason == 'lost_change_viewpoint'
        f.repositions += 1
    f.start_observing(60.0)
    d, _ = run(f, [(10.0, lost, None)], t0=60.0, cfg=cfg)
    assert d.skill == 'dismiss' and d.reason == 'person_lost'


def test_single_moving_blip_is_not_moved():
    f = Finding()
    f.start_observing(0.0)
    d, _ = run(f, [(4.0, obs(), FLOOR), (0.4, obs(activity='moving'), FLOOR), (12.0, obs(), FLOOR)])
    assert d.skill == 'report_emergency'


def test_restart_settle_when_robot_still_moving():
    f = Finding()
    f.start_observing(0.0)
    t = 0.0
    for _ in range(20):                  # 4초 동안 로봇이 계속 미끄러짐 → 매번 대기 재시작
        f.restart_settle(t)
        f.update(obs(activity='moving'), t, FLOOR)
        assert decide(f.summary(t)).skill == 'keep_observing'
        t += 0.2
    assert not f.moved


def test_far_candidate_approaches_first():
    f = Finding()
    f.update(obs(), 0.0, FLOOR)
    f.distance = 1.6
    assert decide(f.summary(0.0)).skill == 'approach'
    f.distance = 0.8
    assert decide(f.summary(0.0)).skill == 'stop_and_observe'


def test_movement_after_lying_keeps_watching():
    f = Finding()
    f.start_observing(0.0)
    d, _ = run(f, [(4.0, obs(), FLOOR), (2.0, obs(posture='unknown', lying=False, activity='moving'), FLOOR)])
    assert d.skill == 'keep_observing' and d.reason == 'lying_seen_watch_recovery'
    assert f.moved


def test_candidate_only_leads_to_reposition_not_lost():
    f = Finding()
    f.start_observing(0.0)
    o = obs(detected=False, lying=False, posture='unknown', conf=0.4)
    o['candidate'] = True
    d, _ = run(f, [(10.0, o, None)])
    assert d.skill == 'reposition'


def test_observing_ignores_position_jumps_and_candidates():
    f = Finding()
    f.update(obs(), 0.0, FLOOR)                                   # 순찰 중 (1.0, 0.0)
    f.start_observing(0.0)
    o = obs(detected=False, lying=False, posture='unknown', conf=0.4)
    f.update(o, 0.2, ('floor', None, (-0.3, -0.3)))               # 후보 박스 → 무시
    assert f.position == (1.0, 0.0)
    f.update(obs(), 0.4, ('floor', None, (2.0, 1.0)))             # 확정이지만 1.4m 튐 → 무시
    assert f.position == (1.0, 0.0)
    f.update(obs(), 0.6, ('floor', None, (1.1, 0.1)))             # 확정·근처 → 갱신
    assert f.position == (1.1, 0.1)



def test_observe_timeout_repositions_then_reports_suspected():
    # 누움은 확정인데 activity 가 계속 unknown (12/12 Gazebo 정면 누움) → 30초마다 다시 보기 → 다 쓰면 suspected 신고
    cfg = PolicyConfig()
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    f.start_observing(0.0)
    unknown = obs(activity='unknown')
    for i in range(cfg.max_repositions):
        d, t = run(f, [(60, unknown, FLOOR)], t0=f.observe_started, cfg=cfg)
        assert d.skill == 'reposition' and d.reason == 'observe_timeout_change_viewpoint'
        assert t - f.observe_started >= cfg.observe_timeout_sec - 0.01
        f.repositions += 1
        f.start_observing(t + 5.0)
    d, t = run(f, [(60, unknown, FLOOR)], t0=f.observe_started, cfg=cfg)
    assert d.skill == 'report_emergency' and d.severity == 'suspected'
    assert d.reason == 'lying_on_floor_unconfirmed(observe_timeout)'


def test_observe_timeout_without_lying_dismisses():
    cfg = PolicyConfig(max_repositions=0)
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    f.start_observing(0.0)
    # 누움 확정이 잠깐씩만 잡히고 검출이 계속 끊김 (놓침 3초 미만) → 바닥 누움 합계 10초 미만 → 시간 상한 → dismiss
    seq = [(0.4, obs(activity='unknown'), FLOOR),
           (1.6, obs(detected=False, lying=False, posture='unknown', activity='unknown'), FLOOR)] * 20
    d, _ = run(f, seq, cfg=cfg)
    assert d.skill == 'dismiss' and d.reason == 'observe_timeout'


def test_restart_settle_does_not_extend_timeout():
    cfg = PolicyConfig(max_repositions=0)
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    f.start_observing(0.0)
    f.restart_settle(20.0)                          # 로봇이 미끄러져 대기 다시
    assert f.summary(31.0)['observe_elapsed'] == 31.0


def test_normal_report_is_emergency_severity_and_first_position_kept():
    f = Finding()
    f.update(obs(), 0.0, FLOOR)
    f.start_observing(0.0)
    d, _ = run(f, [(15, obs(), ('floor', None, (1.2, 0.1)))])
    assert d.skill == 'report_emergency' and d.severity == 'emergency'
    assert f.first_position == (1.0, 0.0) and f.position == (1.2, 0.1)


# ---------------------------------------------------------------- 끼임 (stuck.py)
from tb3_core.stuck import StallMonitor, rear_clear  # noqa: E402


def _feed_stall(m, sec, cmd, odom, t0=0.0, dt=0.1):
    t, hit = t0, False
    for _ in range(int(round(sec / dt))):
        m.on_cmd(*cmd, t)
        hit = m.update(*odom, t) or hit
        t += dt
    return hit, t


def test_stall_when_commanded_but_not_moving():
    m = StallMonitor(stall_sec=3.0)
    hit, t = _feed_stall(m, 2.5, (0.0, 0.7), (0.0, 0.0))
    assert not hit                                   # 3초 전에는 아님
    hit, t = _feed_stall(m, 1.0, (0.0, 0.7), (0.0, 0.0), t0=t)
    assert hit                                       # 12/12 Gazebo: 회전 명령 0.7 인데 바퀴 0
    hit, t = _feed_stall(m, 5.0, (0.0, 0.7), (0.0, 0.0), t0=t)
    assert not hit                                   # 한 번 보고하면 reset 전까지 조용히
    m.reset()
    hit, _ = _feed_stall(m, 3.5, (0.0, 0.7), (0.0, 0.0), t0=t)
    assert hit


def test_no_stall_when_moving_or_no_command():
    m = StallMonitor(stall_sec=3.0)
    assert not _feed_stall(m, 10, (0.2, 0.0), (0.19, 0.0))[0]      # 잘 움직임
    assert not _feed_stall(m, 10, (0.0, 0.0), (0.0, 0.0))[0]       # 명령 없음(정지)
    assert not _feed_stall(m, 10, (0.0, 0.05), (0.0, 0.0))[0]      # 관찰 중 방향 유지 같은 작은 명령
    m2 = StallMonitor(stall_sec=3.0)
    m2.on_cmd(0.0, 0.7, 0.0)                                       # 명령이 끊겨 오래됨
    assert not any(m2.update(0.0, 0.0, 1.0 + 0.1 * i) for i in range(50))


def test_stall_interrupted_by_motion_restarts_count():
    m = StallMonitor(stall_sec=3.0)
    _, t = _feed_stall(m, 2.0, (0.2, 0.0), (0.0, 0.0))
    _, t = _feed_stall(m, 0.5, (0.2, 0.0), (0.2, 0.0), t0=t)       # 잠깐 움직임
    hit, _ = _feed_stall(m, 2.0, (0.2, 0.0), (0.0, 0.0), t0=t)
    assert not hit


def test_rear_clear():
    n = 360
    inc = 2 * math.pi / n
    ranges = [1.0] * n
    assert rear_clear(ranges, 0.0, inc)
    ranges[180] = 0.2                                # 바로 뒤 20cm 에 물체
    assert not rear_clear(ranges, 0.0, inc)
    ranges = [float('inf')] * n                      # 유효값 없음 = 모름 → 위험으로 봄
    assert not rear_clear(ranges, 0.0, inc)
    ranges = [1.0] * n
    ranges[0] = 0.1                                  # 앞(0°)이 막힌 건 상관없음
    assert rear_clear(ranges, 0.0, inc)
    ranges = [1.0] * n
    ranges[0] = 0.1                                  # angle_min=-π 면 0번이 뒤쪽 → 막힘
    assert not rear_clear(ranges, -math.pi, inc)



def test_disc_points():
    from tb3_core.geometry import disc_points
    pts = disc_points((1.0, -0.5), radius=0.15, step=0.05)
    assert all(math.hypot(x - 1.0, y + 0.5) <= 0.15 + 1e-6 for x, y, _ in pts)
    assert (1.0, -0.5, 0.1) in pts and len(pts) == 29          # 7x7 격자 중 원 안


# ---------------------------------------------------------------- Step 6: 접근점·응급 흐름
from tb3_core.emergency import EmergencyFlow  # noqa: E402
from tb3_core.geometry import approach_candidates  # noqa: E402


def test_approach_candidates_free_nearest_and_separated():
    # x < 0.5 쪽은 벽(100), 나머지 빈칸(0). 로봇은 (2, 0)
    def cost(x, y):
        return 100 if x < 0.5 else 0
    c = approach_candidates((1.0, 0.0), (2.0, 0.0), 0.7, 3, cost)
    assert len(c) == 3
    assert abs(c[0][0] - 1.7) < 1e-6 and abs(c[0][1]) < 1e-6       # 로봇 쪽 가장 가까운 점
    assert all(x >= 0.5 for x, _, _ in c)
    ths = [math.atan2(y, x - 1.0) for x, y, _ in c]
    assert all(abs(math.atan2(math.sin(a - b), math.cos(a - b))) >= math.radians(60) - 1e-6
               for i, a in enumerate(ths) for b in ths[i + 1:])
    assert abs(abs(c[0][2]) - math.pi) < 1e-6                        # 대상을 바라봄
    assert approach_candidates((1.0, 0.0), (2.0, 0.0), 0.7, 3, lambda x, y: None) == []   # costmap 없음


def _pick_fixed(pts):
    return lambda target, dist, n, avoid=(): list(pts.get(dist, []))[:n]


def _run_flow(fl, script, pick, t0=0.0, dt=0.2):
    """script: [(초, nav_state, obs, pose)] → 모든 행동 목록"""
    t, acts = t0, []
    for sec, nav, o, pose in script:
        for _ in range(int(round(sec / dt))):
            acts += fl.step(t, nav_state=nav, obs=o, pose=pose, pick=pick)
            t += dt
    return acts


SEEN = {'detected': True, 'confidence': 0.8, 'posture': 'lying', 'activity': 'stationary', 'frame_conf': 0.8}
NONE = {'detected': False, 'confidence': None, 'posture': 'unknown', 'activity': 'unknown', 'frame_conf': 0.0}


def _kinds(acts):
    return [a[1] if a[0] == 'event' else a[0] for a in acts]


def test_flow_path_a_approach_arrive_find():
    pick = _pick_fixed({0.7: [(1.7, 0.0, math.pi)], 1.0: []})
    fl = EmergencyFlow((1.0, 0.0))
    acts = _run_flow(fl, [(0.2, 'idle', NONE, (0, 0, 0)), (2.0, 'moving', NONE, (1, 0, 0)),
                          (0.2, 'arrived', NONE, (1.7, 0, math.pi)), (3.0, 'arrived', SEEN, (1.7, 0, math.pi))], pick)
    assert _kinds(acts)[:4] == ['go_to', 'arrived', 'person_found', 'found']
    pf = [a for a in acts if a[0] == 'event' and a[1] == 'person_found'][0][2]
    assert pf['evidence'] == {'posture': 'lying', 'surface': 'unknown', 'activity': 'stationary',
                              'voice_response': 'unknown'}
    assert fl.phase == 'found' and ('found', (1.0, 0.0)) in acts


def test_flow_nav_failed_tries_next_point():
    pick = _pick_fixed({0.7: [(1.7, 0.0, math.pi), (1.0, 0.7, -math.pi / 2)], 1.0: []})
    fl = EmergencyFlow((1.0, 0.0))
    acts = _run_flow(fl, [(0.2, 'idle', NONE, (0, 0, 0)), (0.2, 'failed', NONE, (0, 0, 0)),
                          (1.0, 'moving', NONE, (0, 0, 0))], pick)
    gos = [a for a in acts if a[0] == 'go_to']
    assert [g[1:3] for g in gos] == [(1.7, 0.0), (1.0, 0.7)]
    assert 'nav_failed' in _kinds(acts)


def test_flow_not_found_spins_then_alt_points_then_reports():
    pick = _pick_fixed({0.7: [(1.7, 0.0, math.pi)], 1.0: [(2.0, 0.0, math.pi), (1.0, 1.0, -math.pi / 2)]})
    fl = EmergencyFlow((1.0, 0.0))
    yaw = [0.0]
    t, acts = 0.0, []
    for i in range(600):
        a = fl.step(t, nav_state='idle' if i == 0 else 'arrived', obs=NONE, pose=(1.7, 0.0, yaw[0]), pick=pick)
        if any(x[0] == 'spin' for x in a):
            yaw[0] = math.atan2(math.sin(yaw[0] + 0.1), math.cos(yaw[0] + 0.1))   # 0.5rad/s × 0.2s
        acts += a
        t += 0.2
        if fl.phase == 'not_found':
            break
    k = _kinds(acts)
    assert k.count('go_to') == 3                                   # 첫 접근점 + 다른 접근점 2곳
    assert k[-1] == 'person_not_found' and fl.phase == 'not_found'
    assert k.count('spin') >= 60                                   # 2π / 0.1rad ≈ 63틱 (회전은 한 번만)
    assert k.count('spin') < 80
    assert acts[-1][2] == {}                                       # detail null (명세)
    assert len(fl.visited) == 3 and fl.spun is True


def test_flow_spin_stops_when_person_appears():
    pick = _pick_fixed({0.7: [(1.7, 0.0, math.pi)], 1.0: []})
    fl = EmergencyFlow((1.0, 0.0))
    _run_flow(fl, [(0.2, 'idle', NONE, (0, 0, 0)), (0.2, 'arrived', NONE, (1.7, 0, 0)),
                   (6.0, 'arrived', NONE, (1.7, 0, 0))], pick)
    assert fl.phase == 'spinning'
    acts = _run_flow(fl, [(0.2, 'arrived', SEEN, (1.7, 0, 0.3)), (3.0, 'arrived', SEEN, (1.7, 0, 0.3))], pick)
    assert acts[0] == ('stop',) and fl.phase == 'found'


def test_flow_path_b_found_immediately_and_assessment_update():
    fl = EmergencyFlow((1.8, -0.5), known_person=True)
    acts = fl.step(0.0, nav_state='idle', obs=SEEN, pose=(1.2, -0.2, 0), pick=None, ground=('floor', (1.8, -0.48)))
    assert acts[0][1] == 'person_found' and acts[0][2]['evidence']['surface'] == 'floor'
    stand = dict(SEEN, posture='standing', activity='moving')
    assert _run_flow(fl, [(1.0, 'idle', stand, (1.2, -0.2, 0))], None, t0=1.0) == []   # 3초 전에는 갱신 안 함
    acts = _run_flow(fl, [(3.0, 'idle', stand, (1.2, -0.2, 0))], None, t0=2.0)
    ups = [a for a in acts if a[0] == 'event' and a[1] == 'assessment_updated']
    assert len(ups) == 1 and ups[0][2]['evidence']['posture'] == 'standing'
    assert ups[0][2]['evidence']['surface'] == 'floor'


def test_approach_candidates_avoid_visited():
    c = approach_candidates((0.0, 0.0), (1.0, 0.0), 1.0, 2, lambda x, y: 0, avoid=[(0.9, 0.1)])
    assert all(math.hypot(x - 0.9, y - 0.1) >= 0.5 for x, y, _ in c) and len(c) == 2


def test_approach_candidates_fill_when_spacing_too_strict():
    # 반원만 비어 있음 → 60° 간격으로 3곳이 안 되면 0.5m 이상 떨어진 점으로 채움
    def cost(x, y):
        return 0 if y >= -1e-9 and x >= -1e-9 else 100
    c = approach_candidates((0.0, 0.0), (1.0, 0.0), 1.0, 2, cost, sep_deg=120.0)
    assert len(c) == 2 and math.hypot(c[0][0] - c[1][0], c[0][1] - c[1][1]) >= 0.5


def test_flow_path_b_keeps_report_evidence_when_frame_unclear():
    ev = {'posture': 'lying', 'surface': 'floor', 'activity': 'stationary', 'voice_response': 'unknown'}
    fl = EmergencyFlow((1.8, -0.5), known_person=True, known_evidence=ev)
    acts = fl.step(0.0, nav_state='idle', obs=NONE, pose=(1.2, -0.2, 0), pick=None)
    assert acts[0][2]['evidence'] == ev


# ---------------------------------------------------------------- 12/13 마지막 판단: 시점 누적 증거 → suspected
def _weak(lying=True):
    """약한 후보: 확정(0.55) 검출은 없고 후보(0.30) 누움만"""
    o = obs(detected=False, lying=False, posture='unknown', activity='unknown', conf=0.4)
    o['candidate'] = True
    o['cand_lying_ratio'] = 1.0 if lying else 0.0
    return o


def _views(f, cfg, seqs):
    d = None
    for i, seq in enumerate(seqs):
        f.start_observing(i * 100.0)
        d, _ = run(f, seq, t0=i * 100.0, cfg=cfg)
        if d.skill != 'reposition':
            return d, i
        f.repositions += 1
    return d, len(seqs)


def test_final_call_weak_candidate_two_views_reports_suspected():
    cfg = PolicyConfig(max_repositions=1)
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    d, _ = _views(f, cfg, [[(10.0, _weak(), None)], [(10.0, _weak(), None)]])
    assert d.skill == 'report_emergency' and d.severity == 'suspected'
    assert d.reason.startswith('lying_candidate_multi_view')


def test_final_call_weak_candidate_one_view_dismisses():
    # 두 번째 시점에선 아무것도 안 보임 → 한 각도에서만 잡힌 약한 후보 = 물체 오검출일 수 있음 → dismiss
    cfg = PolicyConfig(max_repositions=1)
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    lost = obs(detected=False, lying=False, posture='unknown', conf=0.0)
    lost['candidate'] = False
    d, _ = _views(f, cfg, [[(10.0, _weak(), None)], [(10.0, lost, None)]])
    assert d.skill == 'dismiss' and d.reason == 'person_lost'


def test_final_call_strong_first_view_not_cancelled_by_bad_second_view():
    # 첫 시점: 누움 확정 12.5초(정지는 못 확인 = activity unknown) → 두 번째 시점(머리 쪽)에선 못 잡음
    # → 누적(OR): 첫 시점 증거가 남아 suspected 신고
    cfg = PolicyConfig(max_repositions=1, observe_timeout_sec=15.0)   # 정착 2.5초 빼고 확정 12.5초
    f = Finding(cfg)
    f.update(obs(), 0.0, FLOOR)
    lost = obs(detected=False, lying=False, posture='unknown', conf=0.0)
    lost['candidate'] = False
    d, _ = _views(f, cfg, [[(20.0, obs(activity='unknown'), FLOOR)], [(10.0, lost, None)]])
    assert d.skill == 'report_emergency' and d.severity == 'suspected'
    assert d.reason == 'lying_on_floor_unconfirmed(person_lost)'


def test_final_call_furniture_candidates_do_not_count():
    cfg = PolicyConfig(max_repositions=1)
    f = Finding(cfg)
    f.update(obs(), 0.0, ('furniture', None, (1.0, 0.0)))
    d, _ = _views(f, cfg, [[(10.0, _weak(), None)], [(10.0, _weak(), None)]])
    assert d.skill == 'dismiss'

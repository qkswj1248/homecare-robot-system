"""VLM 보조 판단 (TEAM_SHARED/vlm_ambiguity_plan.md 5절 시험 목록).
① 답이 없으면 결과가 기존과 같음 ② VLM 이 신고를 취소하지 못함 ③ 마지막 판단이 suspected 로 올라감
④ look_from 으로 다시 보기 순서가 바뀜 + 클라이언트 형식 검사·타임아웃"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from tb3_core.geometry import look_from_rank, side_views
from tb3_core.policy import Finding, PolicyConfig, ask_vlm_early, decide
from tb3_core.vlm_client import VlmClient, crop_box, parse_answer

FLOOR = ('floor', None, (1.0, 0.0))


def obs(detected=True, posture='lying', lying=True, activity='stationary', conf=0.85, candidate=None):
    return {'detected': detected, 'candidate': detected if candidate is None else candidate, 'posture': posture,
            'lying_confirmed': lying, 'cand_lying_ratio': 1.0 if lying else 0.0, 'activity': activity,
            'observation_quality': 'valid', 'frame_posture': posture, 'frame_conf': conf}


def ans(person='yes', posture='lying', surface='floor', occluded_by='none', look_from='none'):
    return {'person': person, 'posture': posture, 'surface': surface, 'occluded_by': occluded_by,
            'look_from': look_from}


LOST = obs(detected=False, lying=False, posture='unknown', conf=0.0, candidate=False)
SITTING = obs(posture='sitting', lying=False)


def run(f, seq, t0=0.0, dt=0.2, cfg=None, trace=None):
    t, d = t0, None
    for sec, o, ground in seq:
        for _ in range(int(round(sec / dt))):
            f.update(o, t, ground)
            d = decide(f.summary(t), cfg)
            if trace is not None:
                trace.append((d.skill, d.reason, d.severity))
            if d.skill in ('report_emergency', 'dismiss', 'reposition'):
                return d, t
            t += dt
    return d, t


def scenario(script, vlm_at=None, cfg=None):
    """script: 시점별 [(초, obs, ground)] 목록. vlm_at: {시점 번호: 답} → 그 시점 관찰 시작 때 넣음. 모든 결정 기록."""
    cfg = cfg or PolicyConfig()
    f, trace, t = Finding(cfg), [], 0.0
    d = None
    for view, seq in enumerate(script):
        f.start_observing(t)
        if vlm_at and view in vlm_at:
            f.add_vlm(vlm_at[view])
        d, t = run(f, seq, t0=t, cfg=cfg, trace=trace)
        if d.skill != 'reposition':
            break
        f.repositions += 1
        t += 5.0
    return d, trace


# ---------------------------------------------------------------- ① 답 없음 = 기존과 완전히 같음
CASES = {
    'still_lying': [[(15, obs(), FLOOR)]],
    'sitting_all_views': [[(10, SITTING, FLOOR)]] * 3,
    'lost_all_views': [[(10, LOST, None)]] * 3,
    'standing': [[(5, obs(posture='standing', lying=False), FLOOR)]],
}


def test_no_vlm_answer_matches_rules_exactly():
    for name, script in CASES.items():
        base, tr0 = scenario(script)
        f = Finding()
        f.add_vlm(None)                      # 실패·타임아웃 = None → 아무 변화 없음
        assert f.summary(0.0)['vlm'] is None and f.summary(0.0)['vlm_floor_person'] is False
        again, tr1 = scenario(script, vlm_at={})
        assert (base.skill, base.reason, base.severity) == (again.skill, again.reason, again.severity), name
        assert tr0 == tr1, name


# ---------------------------------------------------------------- ② 신고를 취소하지 못함
def test_vlm_cannot_cancel_rule_emergency():
    for a in (ans(person='no'), ans(posture='standing', surface='bed'), ans(person='unclear', posture='unclear')):
        d, _ = scenario([[(15, obs(), FLOOR)]], vlm_at={0: a})
        assert d.skill == 'report_emergency' and d.reason == 'lying_on_floor_still' and d.severity == 'emergency'


def test_vlm_no_person_does_not_change_dismiss_paths():
    # VLM 이 '사람 없음'이라고 해도 규칙 결과(여기선 dismiss)와 같아야 함: 낮추는 방향 변화 없음
    for name, script in CASES.items():
        base, _ = scenario(script)
        d, _ = scenario(script, vlm_at={i: ans(person='no', posture='unclear', surface='unclear') for i in range(3)})
        assert (d.skill, d.reason, d.severity) == (base.skill, base.reason, base.severity), name


# ---------------------------------------------------------------- ③ 마지막 판단을 suspected 로 올림
def test_final_call_escalates_when_vlm_saw_person_on_floor():
    script = [[(10, SITTING, FLOOR)]] * 3
    base, _ = scenario(script)
    assert base.skill == 'dismiss' and base.reason == 'not_lying_after_repositions'
    d, _ = scenario(script, vlm_at={0: ans(posture='sitting')})     # 앉아 있어도 '바닥에 사람'이면
    assert d.skill == 'report_emergency' and d.severity == 'suspected'
    assert d.reason == 'vlm_person_on_floor(not_lying_after_repositions)'


def test_final_call_not_escalated_on_bed_or_allowed_zone():
    d, _ = scenario([[(10, SITTING, FLOOR)]] * 3, vlm_at={0: ans(surface='bed')})
    assert d.skill == 'dismiss'
    zone = ('floor', 'bed', (1.0, 0.0))
    d, _ = scenario([[(10, SITTING, zone)]] * 3, vlm_at={0: ans()})
    assert d.skill == 'dismiss'


def test_vlm_lying_counts_as_weak_candidate_per_view():
    # YOLO 는 계속 sitting(확정 아님) → 규칙만이면 dismiss. VLM 이 두 시점에서 '바닥에 누움' → 시점 누적 후보 → suspected
    # (vlm_floor_person 경로와 별개로 cand_floor_views 가 올라가는지 확인)
    script = [[(10, SITTING, FLOOR)]] * 3
    cfg = PolicyConfig()
    f = Finding(cfg)
    t = 0.0
    for view in range(3):
        f.start_observing(t)
        f.add_vlm(ans())
        d, t = run(f, script[view], t0=t, cfg=cfg)
        if d.skill != 'reposition':
            break
        f.repositions += 1
        t += 5.0
    assert f.summary(t)['cand_floor_views'] >= 2
    assert d.skill == 'report_emergency' and d.reason == 'lying_candidate_multi_view(not_lying_after_repositions)'


def test_old_view_answer_is_not_evidence_for_new_view():
    f = Finding()
    f.start_observing(0.0)
    f.add_vlm(ans())
    assert f._vlm_lying_floor()
    f.repositions += 1
    f.start_observing(10.0)
    assert not f._vlm_lying_floor()          # 다른 시점에서 받은 답
    assert f.summary(10.0)['vlm_floor_person']   # 단 '바닥에 사람을 본 적 있음'은 유지


# ---------------------------------------------------------------- 가려짐: 사라짐이 아니라 다시 보기 1번 더
def test_occluded_gets_one_extra_reposition_then_final_call():
    script = [[(10, LOST, None)]] * 4
    base, tr = scenario(script)
    assert base.reason == 'person_lost' and sum(1 for x in tr if x[0] == 'reposition') == 2
    occ = ans(person='unclear', posture='unclear', surface='unclear', occluded_by='furniture')
    d, tr = scenario(script, vlm_at={i: occ for i in range(4)})
    reps = [x[1] for x in tr if x[0] == 'reposition']
    assert reps == ['occluded_change_viewpoint'] * 3
    assert d.skill == 'dismiss' and d.reason == 'person_occluded'   # 바닥 사람 증거 없음 → dismiss


def test_occluded_person_on_floor_escalates():
    occ = ans(posture='unclear', occluded_by='blanket')
    d, _ = scenario([[(10, LOST, None)]] * 4, vlm_at={i: occ for i in range(4)})
    assert d.skill == 'report_emergency' and d.reason == 'vlm_person_on_floor(person_occluded)'


# ---------------------------------------------------------------- ④ look_from 으로 순서만 바뀜
def test_look_from_rank_left_right_closer():
    person, robot = (0.0, 0.0), (1.0, 0.0)     # 로봇이 동쪽에서 서쪽(사람)을 봄 → 로봇 왼쪽 = 남쪽
    left, right = side_views(person, robot, 0.8, angles=(-math.pi / 2, math.pi / 2))
    assert left[1] < 0 < right[1]
    assert look_from_rank(left, person, robot, 'left') == 0 and look_from_rank(right, person, robot, 'left') == 1
    assert look_from_rank(right, person, robot, 'right') == 0 and look_from_rank(left, person, robot, 'right') == 1
    near, far = (0.5, 0.1), (1.5, 0.0)
    assert look_from_rank(near, person, robot, 'closer') == 0 and look_from_rank(far, person, robot, 'closer') == 1
    assert look_from_rank(left, person, robot, 'none') == look_from_rank(right, person, robot, 'none') == 0


def test_look_from_reorders_but_keeps_all_candidates():
    person, robot = (0.0, 0.0), (1.0, 0.0)
    goals = side_views(person, robot, 0.8, angles=(math.pi / 2, -math.pi / 2, math.pi / 3, -math.pi / 3))
    ordered = sorted(goals, key=lambda g: look_from_rank(g, person, robot, 'left'))   # 안정 정렬
    assert [g[1] < 0 for g in ordered] == [True, True, False, False]
    assert sorted(ordered) == sorted(goals)


# ---------------------------------------------------------------- 클라이언트: 형식·타임아웃·자르기
def test_parse_answer_rejects_schema_violations():
    ok = json.dumps(ans())
    assert parse_answer(ok).person == 'yes'
    assert parse_answer('```json\n' + ok + '\n```').posture == 'lying'
    assert parse_answer('not json') is None
    assert parse_answer(json.dumps(dict(ans(), person='maybe'))) is None
    bad = ans()
    del bad['look_from']
    assert parse_answer(json.dumps(bad)) is None
    assert parse_answer(None) is None


def test_crop_box_scales_and_pads():
    img = np.zeros((480, 640, 3), np.uint8)
    c = crop_box(img, [300, 200, 340, 260], image_size=(640, 480))
    assert c.shape[0] >= 0.4 * 480 - 1 and c.shape[1] >= 0.4 * 640 - 1
    c2 = crop_box(np.zeros((240, 320, 3), np.uint8), [0, 0, 640, 480], image_size=(640, 480))
    assert c2.shape[:2] == (240, 320)


class _Fake(BaseHTTPRequestHandler):
    reply, delay, seen = '', 0.0, []

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
        _Fake.seen.append(body)
        time.sleep(_Fake.delay)
        data = json.dumps({'choices': [{'message': {'content': _Fake.reply}}]}).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *a):
        pass


def _server():
    srv = ThreadingHTTPServer(('127.0.0.1', 0), _Fake)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, f'http://127.0.0.1:{srv.server_port}'


def test_client_ok_bad_and_timeout():
    srv, url = _server()
    try:
        img = np.full((480, 640, 3), 128, np.uint8)
        _Fake.reply, _Fake.delay, _Fake.seen = json.dumps(ans()), 0.0, []
        a = VlmClient(url, timeout=2.0, images='both').ask(img, box=[300, 200, 340, 260], image_size=(640, 480))
        assert a is not None and a.surface == 'floor' and a.latency >= 0
        body = _Fake.seen[-1]
        assert body['response_format']['type'] == 'json_schema'
        assert sum(1 for c in body['messages'][0]['content'] if c['type'] == 'image_url') == 2   # 전체 + 박스 주변

        _Fake.reply = '{"person": "yes"}'
        c = VlmClient(url, timeout=2.0)
        assert c.ask(img) is None and c.last_error.startswith('schema_violation')

        _Fake.reply, _Fake.delay = json.dumps(ans()), 1.5
        c = VlmClient(url, timeout=0.5)
        t0 = time.monotonic()
        assert c.ask(img) is None and c.last_error.startswith('timeout')
        assert time.monotonic() - t0 < 1.4
    finally:
        _Fake.delay = 0.0
        srv.shutdown()


def test_client_unreachable_returns_none():
    c = VlmClient('http://127.0.0.1:9', timeout=0.5)
    assert c.ask(np.zeros((10, 10, 3), np.uint8)) is None and c.last_error


# ---------------------------------------------------------------- ⑤ 후보(0.30~0.55)만 보이는 자세 미확정 (10절 제안 a)
from tb3_core.policy import CAND_TRIGGER  # noqa: E402

CAND_UNKNOWN = obs(detected=False, candidate=True, posture='unknown', lying=False, conf=0.47)


def patrol_decision(o, cfg, surface='floor', zone=None, box_cut=False):
    f = Finding(cfg)
    f.update(o, 0.0, (surface, zone, (1.0, 0.0), box_cut))
    return decide(f.summary(0.0), cfg)


def test_candidate_stop_only_when_vlm_on():
    off = patrol_decision(CAND_UNKNOWN, PolicyConfig())
    assert off.skill == 'continue_patrol'                  # VLM 꺼짐 = 기존과 같음 (확정 0.55 필요)
    on = PolicyConfig(vlm_candidate_stop=True)
    d = patrol_decision(CAND_UNKNOWN, on)
    assert (d.skill, d.reason) == ('stop_and_observe', CAND_TRIGGER)
    sit = obs(detected=False, candidate=True, posture='sitting', lying=False, conf=0.4)
    assert patrol_decision(sit, on).reason == CAND_TRIGGER
    # 서 있음·가구 위·누워도 되는 구역·박스 잘림(가까이 선 사람)·0.30 미만은 멈추지 않음
    stand = obs(detected=False, candidate=True, posture='standing', lying=False, conf=0.45)
    assert patrol_decision(stand, on).skill == 'continue_patrol'
    assert patrol_decision(CAND_UNKNOWN, on, surface='furniture').skill == 'continue_patrol'
    assert patrol_decision(CAND_UNKNOWN, on, zone='bed').skill == 'continue_patrol'
    assert patrol_decision(CAND_UNKNOWN, on, box_cut=True).skill == 'continue_patrol'
    weak = obs(detected=False, candidate=False, posture='unknown', lying=False, conf=0.2)
    assert patrol_decision(weak, on).skill == 'continue_patrol'
    # 확정 검출이면 예전 규칙(unclear_posture_on_floor)이 먼저
    sure = obs(detected=True, posture='unknown', lying=False, conf=0.7)
    assert patrol_decision(sure, on).reason == 'unclear_posture_on_floor'


def cand_stop(cfg, vlm=None, failed=False, seq=None):
    f = Finding(cfg)
    f.trigger = CAND_TRIGGER
    f.start_observing(0.0)
    if vlm is not None:
        f.add_vlm(vlm, view=0)
    f.vlm_failed = failed
    trace = []
    d, t = run(f, seq or [(15, CAND_UNKNOWN, FLOOR)], cfg=cfg, trace=trace)
    return d, trace, f


def test_candidate_stop_withdrawn_when_vlm_says_not_fallen():
    cfg = PolicyConfig(vlm_candidate_stop=True)
    for v in (ans(person='no', posture='unclear', surface='unclear'), ans(posture='standing'),
              ans(posture='sitting'), ans(surface='bed')):
        d, _, _ = cand_stop(cfg, vlm=v)
        assert (d.skill, d.reason) == ('dismiss', 'vlm_candidate_not_fallen'), v
    d, _, _ = cand_stop(cfg, failed=True)                  # 답 못 받음 → 규칙만일 때처럼 지나감
    assert (d.skill, d.reason) == ('dismiss', 'vlm_candidate_not_fallen')


def test_candidate_stop_waits_while_answer_pending():
    cfg = PolicyConfig(vlm_candidate_stop=True)
    f = Finding(cfg)
    f.trigger = CAND_TRIGGER
    f.start_observing(0.0)
    d, _ = run(f, [(3.0, CAND_UNKNOWN, FLOOR)], cfg=cfg)
    assert d.skill == 'keep_observing'                    # 답 대기 중에는 거두지 않음


def test_candidate_stop_continues_and_escalates_when_vlm_sees_fallen():
    cfg = PolicyConfig(vlm_candidate_stop=True)
    for v in (ans(), ans(posture='unclear'), ans(surface='unclear')):
        d, trace, _ = cand_stop(cfg, vlm=v)
        assert (d.skill, d.reason) == ('reposition', 'posture_unclear_change_viewpoint'), v
        assert ('dismiss', 'vlm_candidate_not_fallen', 'emergency') not in trace
    # 머리가 카메라 쪽 누움: 모든 시점에서 후보 unknown, VLM 은 처음 시점에서 바닥 누움 → 마지막 판단 suspected
    script = [[(10, CAND_UNKNOWN, FLOOR)]] * 3
    cfg_f = PolicyConfig(vlm_candidate_stop=True)
    f, t = Finding(cfg_f), 0.0
    f.trigger = CAND_TRIGGER
    for view, seq in enumerate(script):
        f.start_observing(t)
        if view == 0:
            f.add_vlm(ans(), view=0)
        d, t = run(f, seq, t0=t, cfg=cfg_f)
        if d.skill != 'reposition':
            break
        f.repositions += 1
    assert d.skill == 'report_emergency' and d.severity == 'suspected'


def test_candidate_stop_rules_win_when_yolo_sees_more():
    cfg = PolicyConfig(vlm_candidate_stop=True)
    # VLM 이 아니라고 해도, 멈춘 뒤 YOLO 가 바닥 누움을 확정하면 규칙대로 신고 (VLM 은 신고를 막지 못함)
    d, _, _ = cand_stop(cfg, vlm=ans(person='no', posture='unclear', surface='unclear'),
                        seq=[(15, obs(), FLOOR)])
    assert d.skill == 'report_emergency' and d.reason == 'lying_on_floor_still'
    # YOLO 가 확정 검출(앉음)을 봤으면 거두지 않고 규칙대로 다시 보기
    d, _, _ = cand_stop(cfg, vlm=ans(posture='sitting'), seq=[(15, SITTING, FLOOR)])
    assert d.skill == 'reposition'
    # 다른 이유로 멈춘 자리(trigger 가 다름)는 VLM 실패로 거두지 않음
    f = Finding(cfg)
    f.trigger = 'unclear_posture_on_floor'
    f.start_observing(0.0)
    f.vlm_failed = True
    d, _ = run(f, [(15, SITTING, FLOOR)], cfg=cfg)
    assert d.skill == 'reposition'


# ---------------------------------------------------------------- YOLO 누움 후보 + VLM 일치 → 다시 보기 없이 suspected (12/21)
CAND_LYING = {**obs(detected=False, posture='unknown', lying=False, conf=0.45, candidate=True), 'cand_lying_ratio': 1.0,
              'frame_posture': 'lying'}


def fast(cfg, vlm_at, o=CAND_LYING, ground=FLOOR, views=3):
    """실제 순서대로: 순찰 중 후보 위치를 잡고 → 멈춰 관찰 → 다시 보기. (결정, 관찰 시작부터 걸린 초)"""
    f, t = Finding(cfg), 0.0
    f.update(o, t, ground)
    d = None
    for view in range(views):
        f.start_observing(t)
        if view in vlm_at:
            f.add_vlm(vlm_at[view], view=view)
        t0 = t
        d, t = run(f, [(15, o, ground)], t0=t, cfg=cfg)
        if d.skill != 'reposition':
            break
        f.repositions += 1
    return d, t - t0, f.repositions


def test_fast_suspect_when_yolo_candidate_and_vlm_agree():
    cfg = PolicyConfig(vlm_fast_suspect=True)
    d, sec, moves = fast(cfg, {0: ans()})
    assert (d.skill, d.reason, d.severity) == ('report_emergency', 'vlm_yolo_lying_on_floor', 'suspected')
    assert moves == 0 and sec < 10


def test_fast_suspect_needs_both_models_floor_and_flag():
    on = PolicyConfig(vlm_fast_suspect=True)

    def first(cfg, v, o=CAND_LYING):
        return fast(cfg, {} if v is None else {0: v}, o=o, views=1)[0]
    assert first(PolicyConfig(), ans()).skill == 'reposition'                 # 꺼져 있으면 예전과 같음
    assert first(on, None).skill == 'reposition'                              # VLM 답 없음 → 규칙대로 다시 보기
    for v in (ans(person='no'), ans(posture='sitting'), ans(posture='unclear'), ans(surface='bed'),
              ans(surface='unclear')):
        assert first(on, v).skill == 'reposition', v
    assert first(on, ans(), SITTING).skill == 'reposition'                    # YOLO 가 누움을 못 봄


def test_fast_suspect_never_on_bed_even_if_vlm_says_floor():
    # 12/21 실측: VLM 은 침대 위 사람도 surface=floor 라고 답함 → 위치로 구한 구역이 이긴다
    d, _, _ = fast(PolicyConfig(vlm_fast_suspect=True), {0: ans(), 1: ans(), 2: ans()},
                   ground=('furniture', 'bed', (1.0, 0.0)))
    assert d.skill == 'dismiss'


def test_fast_suspect_ignores_answer_from_another_view():
    cfg = PolicyConfig(vlm_fast_suspect=True)
    f = Finding(cfg)
    f.update(CAND_LYING, 0.0, FLOOR)
    f.start_observing(0.0)
    f.add_vlm(ans(), view=0)
    f.repositions = 1
    d, _ = run(f, [(15, CAND_LYING, FLOOR)], cfg=cfg)
    assert d.skill == 'reposition'


def test_ask_early_once_settled_not_only_before_moving():
    on = PolicyConfig(vlm_fast_suspect=True)
    def asks(cfg, o=CAND_LYING, ground=FLOOR):
        f = Finding(cfg)
        f.update(o, 0.0, ground)
        f.start_observing(0.0)
        out = []
        for i in range(1, 31):                                # 3초 (자리 잡기 2.5초 포함, 다시 보기는 6.5초)
            f.update(o, i * 0.1, ground)
            out.append(ask_vlm_early(f.summary(i * 0.1), cfg))
        return out
    a = asks(on)
    assert not any(a[:24]) and all(a[25:])                    # 흔들리는 동안엔 안 묻고, 자리 잡으면 계속 물을 수 있음
    assert not any(asks(PolicyConfig()))                      # 꺼져 있으면 안 물음
    assert not any(asks(on, SITTING)) and not any(asks(on, obs()))            # 누움 후보가 아님 / 이미 확정
    assert not any(asks(on, ground=('furniture', 'bed', (1.0, 0.0))))         # 침대 위

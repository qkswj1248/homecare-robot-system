"""데모 1·2 시나리오 자동 진행 (시뮬 리허설·백업 영상 녹화용). step/demo_scenario.md 의 순서 그대로.

    bash tools/sim/demo.sh up          # 먼저 전부 띄우기 (Gazebo GUI·RViz·판정 화면·MediaMTX)
    bash tools/sim/demo.sh scenario    # 이 스크립트: 데모 1 → 데모 2-B → 데모 2-A
    bash tools/sim/demo.sh scenario 2A # 한 장면만 (1 / 2B / 2A)

화면에 [자막] 줄을 내보낸다 (녹화할 때 그대로 자막·내레이션으로 씀). 마지막에 장면별 통과 여부.
터미널에서 직접 실행하면 응급 중에 멈춰 Enter 를 기다린다 (관제 담당자의 '해제' 역할). 장면 사이도 Enter.
입력이 터미널이 아니면(자동 리허설) 기다리지 않고 VIDEO_HOLD_SEC 뒤 해제.
결과: $TB3_SIM_OUT/demo_scenario.txt
"""
import importlib.util
import json
import os
import sys
import threading
import time
import urllib.request
import uuid

from floor_report import floor_report, open_watch

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('s5', os.path.join(HERE, 'step5_sim_test.py'))
s5 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s5)
say, post, hb, events, wait, spawn, delete, end_emergency = (
    s5.say, s5.post, s5.hb, s5.events, s5.wait, s5.spawn, s5.delete, s5.end_emergency)

# 장면 배치 (시뮬 아레나 좌표, m). 실물은 12/21 에 잰 좌표로 바꾼다
B_FIGURE = ('lying_side', 1.85, -0.45, 3.1416)       # 침실 바닥 (침대 밖)
A_FIGURE = ('lying_side', -0.60, 0.60, 0.0)          # 거실 구석 바닥
A_COORD = (-0.50, 0.50)                              # mmWave 좌표 (사람에서 약 0.14m 어긋남)
MED_FIGURE = ('standing', -0.60, 0.60, -1.30)        # 할머니 자리(med_spot)에 선 자세 (독 앞 접근점 쪽을 바라봄)
VIDEO_HOLD_SEC = 8.0                                 # 사진이 끝난 뒤 실시간 영상을 보여 주는 시간
RESULT = {}
HOME = ['patrol']                                    # 평소 mode: 순찰 운영 patrol, 독 대기 운영(DEMO_IDLE=dock) idle
LAST_END = [0.0]                                     # 마지막 해제 시각 (같은 자리 무시 60초, sim_overrides.yaml)
INTERACTIVE = sys.stdin.isatty()
PI_LOG = os.path.join(s5.S, 'ros_logs', 'pi.log')
WATCH = None


class _TopicWatch(Node):
    """시나리오 검증용 /tb3/speech · /tb3/rec_led 구독 노드."""

    def __init__(self):
        super().__init__('demo_scenario_watch')
        self.lock = threading.Lock()
        self.speeches = []
        self.rec_led = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/tb3/speech', self._on_speech, 10)
        self.create_subscription(Bool, '/tb3/rec_led', self._on_led, latched)

    def _on_speech(self, msg):
        with self.lock:
            self.speeches.append(msg.data)

    def _on_led(self, msg):
        with self.lock:
            self.rec_led = bool(msg.data)

    def speech_mark(self):
        with self.lock:
            return len(self.speeches)

    def speech_since(self, idx):
        with self.lock:
            return list(self.speeches[idx:])

    def led_is(self):
        with self.lock:
            return self.rec_led


def pi_lines():
    if not os.path.isfile(PI_LOG):
        return []
    with open(PI_LOG, encoding='utf-8', errors='replace') as f:
        return f.read().splitlines()


def pause(msg):
    if INTERACTIVE:
        input(f'\n▶ {msg} [Enter] ')


def caption(text):
    say(f'[자막] {text}')


def stream_path(sid):
    try:
        with urllib.request.urlopen('http://127.0.0.1:9997/v3/paths/list', timeout=2) as r:
            return next((it for it in json.loads(r.read()).get('items', []) if it.get('name') == sid), {})
    except (OSError, ValueError):
        return {}


def stream_alive(sid):
    path = stream_path(sid)
    return bool(path.get('ready') or path.get('online'))


def stream_events(eid):
    """interface H절: stream_id 를 실은 이벤트들 (송출을 시작한 이벤트). emergency_started 에는 없어야 한다."""
    return [x for x in ev_of(eid) if (x.get('detail') or {}).get('stream_id')]


def ev_of(eid):
    return [e for e in events() if e.get('event_id') == eid]


def emergency_part(tag, n0, timeout, stream_at, evidence=None):
    """emergency_started 를 기다렸다가 사람 확인·사진·영상·해제·순찰 복귀까지. 통과 여부를 돌려준다.
    stream_at: 영상 송출을 시작해야 하는 이벤트 type (interface H절: 2B=person_found, 2A=arrived)"""
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], timeout, step=0.5)
    if not st:
        say(f'{tag} emergency_started 없음 NG')
        return False
    e = st[0]
    eid = e['event_id']
    early = bool((e.get('detail') or {}).get('stream_id'))
    caption(f'응급 시작 {eid}: source={e["source"]}, severity={e["severity"]} → 관제 화면 알림'
            f'{" (NG: 출동 때 stream_id)" if early else " (영상은 아직 없음)"}')
    def observed():
        history = ev_of(eid)
        if evidence:
            evidence.observe(history)
        return [x for x in history if x['type'] in ('person_found', 'person_not_found')]
    if evidence:
        wait(lambda: observed() or stream_events(eid), 90, step=0.5)
        if stream_events(eid) and wait(lambda: stream_alive(eid), 10):
            url = 'http://localhost:8889/' + eid + '/'
            caption('첫 관찰 위치부터 실시간 송출 · ' + url)
            if INTERACTIVE:
                open_watch(url)
    found = wait(observed, 150, step=0.5)
    if evidence and found and found[0]['type'] == 'person_found':
        evidence.snapshot('found')
        caption('시점을 바꿔 사람 발견')
    sw = wait(lambda: stream_events(eid), 20, step=0.5)
    sid, where = (sw[0]['detail']['stream_id'], sw[0]['type']) if sw else (None, None)
    alive = wait(lambda: stream_alive(sid), 15) if sid else None
    led_on = bool(wait(lambda: WATCH is not None and WATCH.led_is() is True, 10, step=0.2)) if sid else False
    caption(f'실시간 영상: {where} 때 시작(기대 {stream_at}), rec_led={led_on}, '
            f'{"송출 중 → 윈도우 브라우저에서 http://localhost:8889/" + sid if alive else "MediaMTX 경로 없음"}')
    if found:
        f = found[0]
        caption(f'{"사람 확인" if f["type"] == "person_found" else "사람 못 찾음"}: evidence={f.get("evidence")}')
    done = wait(lambda: [x for x in ev_of(eid) if x['type'] == 'capture_done'], 90, step=1.0)
    if done:
        caption(f'현장 사진 전송 끝: {done[0].get("detail")}')
    if INTERACTIVE:
        h = hb()
        say(f'지금 heartbeat: mode={h["mode"]}, event_id={h["event_id"]}, nav_state={h["nav_state"]}, '
            f'사람 {h["person"]["posture"]}/{h["person"]["activity"]}')
        say('로그는 다른 WSL 터미널에서: bash tools/sim/demo.sh log')
        pause('응급 상태 유지 중입니다. 다 봤으면 Enter → 관제 해제(end_emergency)')
    else:
        time.sleep(VIDEO_HOLD_SEC)
    caption('담당자가 관제 화면에서 응급 해제 → end_emergency')
    end_emergency(tag)
    LAST_END[0] = time.monotonic()
    back = wait(lambda: hb() and hb()['mode'] == HOME[0] and hb()['event_id'] is None, 20)
    led_off = bool(wait(lambda: WATCH is not None and WATCH.led_is() is False, 10, step=0.2))
    seq = [x['type'] for x in ev_of(eid)]
    caption(f'순찰 복귀 {"OK" if back else "NG"} (rec_led 소등={led_off}). 이벤트: {" → ".join(seq)}')
    return bool(found and found[0]['type'] == 'person_found' and done and back and 'emergency_ended' in seq
                and not early and where == stream_at and alive and led_on and led_off)


def dock_scene():
    """독 대기 운영 (DEMO_IDLE=dock): HOME 벽 앞 정차(docked) → 낙상 좌표 → 후진 이탈·출동 → 해제 → 다시 정차."""
    caption('HOME 대기: 로봇은 평소 거실 벽 HOME 마커 앞에서 렌즈가 벽을 본 채 기다린다')
    t0 = time.monotonic()
    d1 = wait(lambda: hb() and hb()['docked'], 180, step=1.0)
    h = hb()
    caption(f'HOME 정차 {"OK" if d1 else "NG"} ({time.monotonic() - t0:.0f}초): mode={h["mode"]} docked={h["docked"]} '
            f'pose={h["pose"]} room={h["room"]}')
    if not d1:
        RESULT['dock'] = False
        return
    left = 65 - (time.monotonic() - LAST_END[0])     # 같은 자리 해제 뒤 무시 60초 (sim_overrides) 가 지나야 다시 찾음
    if left > 0:
        say(f'같은 자리 무시 시간이 남아 {left:.0f}초 대기')
        time.sleep(left)
    spawn(*A_FIGURE)
    n0 = len(events())
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': A_COORD[0], 'y': A_COORD[1]},
                           'ttl': 30})
    left = wait(lambda: hb() and not hb()['docked'] and hb()['mode'] == 'emergency', 15, step=0.5)
    caption(f'좌표 수신 → HOME 에서 후진 이탈 {"OK" if left else "NG"} → 출동')
    ok = emergency_part('dock', n0, 15, 'arrived')
    delete()
    t1 = time.monotonic()
    d2 = wait(lambda: hb() and hb()['docked'] and hb()['mode'] == 'idle', 180, step=1.0)
    h2 = hb() or {}
    caption(f'해제 뒤 HOME 복귀 {"OK" if d2 else "NG"} ({time.monotonic() - t1:.0f}초): pose={h2.get("pose")}')
    RESULT['dock'] = bool(d1 and left and ok and d2)
    time.sleep(3)


def occluded_scene():
    from occlusion import scene
    RESULT['occluded'] = False
    if not wait(lambda: (hb() or {}).get('docked'), 150, step=1):
        say('HOME 정차 필요 · DEMO_IDLE=dock')
        return
    time.sleep(max(0, 65 - (time.monotonic() - LAST_END[0])))
    models = []
    evidence = scene.Evidence(WATCH, s5.S, caption)
    n0 = len(events())
    try:
        scene.place_shelf()
        models.append('shelf')
        if not spawn(*scene.FIGURE):
            return
        models.append('figure')
        time.sleep(3)
        caption('책장 뒤 바닥에 인형 배치 · 로봇 카메라로 직접 탐색')
        pause('mmWave 모의 좌표 출동')
        n0 = len(events())
        post('/mock/command', {'command': 'simulate_mmwave',
             'parameters': {'x': A_COORD[0], 'y': A_COORD[1]}, 'ttl': 30})
        ok = emergency_part('occluded', n0, 20, 'arrived', evidence)
    finally:
        for name in reversed(models):
            delete(name)
        history = events()[n0:]
        eid = next((e['event_id'] for e in history if e['type']=='emergency_started'), None)
        demonstrated = evidence.finish([e for e in history if e.get('event_id') == eid])
    back = wait(lambda: (hb() or {}).get('docked'), 150, step=1)
    RESULT['occluded'] = bool(ok and demonstrated and back)
    say(f"occluded {'OK' if RESULT['occluded'] else 'NG'} · 가림 후 재발견={demonstrated}, HOME={bool(back)}")


def med_scene():
    """복약 배달 (DEMO_IDLE=dock):
    1) 할머니 자리에 선 마네킹 → deliver_medication → delivering → delivered → 15초 대기 → 독 재정차
    2) 사람 없음 → deliver_medication → delivering → 360° 탐색 → person_not_seen → 독 재정차 (응급 아님)
    """
    caption('복약 배달 1 · 할머니 자리에 사람이 있음: 적재 완료 후 deliver_medication 명령 수신')
    t0 = time.monotonic()
    d1 = wait(lambda: hb() and hb().get('docked') and hb()['mode'] == 'idle', 180, step=1.0)
    if not d1:
        caption('독 정차 대기 실패 NG')
        RESULT['med'] = False
        return
    n0 = len(events())
    sp0, pi0 = WATCH.speech_mark(), len(pi_lines())
    spawn(*MED_FIGURE)
    c1 = post('/mock/command', {'command': 'deliver_medication', 'ttl': 30})
    cid1 = c1['command_id']
    g1 = wait(lambda: (h := hb()) and not h.get('docked') and h['mode'] == 'idle'
              and h.get('medication') == {'command_id': cid1, 'state': 'delivering'}, 25, step=0.5)
    caption(f'배달 출발({cid1}) {"OK" if g1 else "NG"}: mode=idle 유지, state=delivering, 독 후진 이탈')
    deliv = wait(lambda: (h := hb()) and h.get('medication') == {'command_id': cid1, 'state': 'delivered'},
                 200, step=0.5)
    t_deliv = time.monotonic()
    caption(f'사람 확인·음성 안내 → state=delivered {"OK" if deliv else "NG"} ({t_deliv - t0:.0f}초) → 15초 대기 후 복귀')
    d2 = wait(lambda: (h := hb()) and h.get('docked') and h['mode'] == 'idle', 180, step=1.0)
    dt_back = time.monotonic() - t_deliv
    h_back1 = hb() or {}
    keep1 = h_back1.get('medication') == {'command_id': cid1, 'state': 'delivered'}
    caption(f'15초 대기 + HOME 재정차 {"OK" if d2 else "NG"} (전달 후 {dt_back:.0f}초, 상태 유지={keep1}, pose={h_back1.get("pose")})')
    delete()
    ok1 = bool(g1 and deliv and d2 and dt_back >= 15.0 and keep1 and len(events()) == n0)
    if not ok1:
        say(f'med(사람 있음) NG: g1={bool(g1)} deliv={bool(deliv)} d2={bool(d2)} dt_back={dt_back:.1f}s '
            f'keep1={keep1} events={len(events()) - n0}')
        RESULT['med'] = False
        return
    time.sleep(3)

    caption('복약 배달 2 · 자리에 사람이 없음: 제자리 360° 확인 후 person_not_seen 보고 및 복귀(응급 아님)')
    t2 = time.monotonic()
    c2 = post('/mock/command', {'command': 'deliver_medication', 'ttl': 30})
    cid2 = c2['command_id']
    g2 = wait(lambda: (h := hb()) and not h.get('docked') and h['mode'] == 'idle'
              and h.get('medication') == {'command_id': cid2, 'state': 'delivering'}, 25, step=0.5)
    not_seen = wait(lambda: (h := hb()) and h.get('medication') == {'command_id': cid2, 'state': 'person_not_seen'},
                    240, step=0.5)
    caption(f'360° 탐색 후 미발견 → state=person_not_seen {"OK" if not_seen else "NG"} ({time.monotonic() - t2:.0f}초)')
    d3 = wait(lambda: (h := hb()) and h.get('docked') and h['mode'] == 'idle', 180, step=1.0)
    h_back2 = hb() or {}
    keep2 = h_back2.get('medication') == {'command_id': cid2, 'state': 'person_not_seen'}
    no_ev = len(events()) == n0
    sp_got = [m for m in WATCH.speech_since(sp0) if m == 'med_reminder']
    pi_got = any('재생(log): med_reminder' in ln for ln in pi_lines()[pi0:])
    sp_ok = sp_got == ['med_reminder'] and pi_got
    caption(f'미전달 후 HOME 재정차 {"OK" if d3 else "NG"} (상태 유지={keep2}, 응급 이벤트 없음={no_ev}, '
            f'med_reminder 1회={sp_ok} [{len(sp_got)}회, pi.log={pi_got}], pose={h_back2.get("pose")})')
    RESULT['med'] = bool(ok1 and g2 and not_seen and d3 and keep2 and no_ev and sp_ok)
    say(f'med {"OK" if RESULT["med"] else "NG"}')
    time.sleep(3)


def demo1():
    caption('데모 1 · 평상시: 로봇이 거실↔침실을 순찰하며 위치·관찰 상태를 관제 화면에 보낸다')
    rooms = set()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 40:
        h = hb()
        if h:
            rooms.add(h['room'])
        time.sleep(1.0)
    h = hb()
    caption(f'heartbeat: mode={h["mode"]}, room={h["room"]}, nav_state={h["nav_state"]}, '
            f'사람 detected={h["person"]["detected"]} — 40초 동안 지나간 방 {sorted(r for r in rooms if r)}')
    RESULT['1'] = h['mode'] == 'patrol' and {'living', 'bedroom'} <= rooms


def demo2b():
    caption('데모 2-B · 순찰 중 발견: 침실 바닥에 인형이 쓰러져 있다')
    n0 = len(events())
    sp0, pi0 = WATCH.speech_mark(), len(pi_lines())
    spawn(*B_FIGURE)
    caption('로봇이 누운 사람을 보고 멈춰 10초 관찰 → 움직임이 없으면 응급')
    ok = emergency_part('2B', n0, 150, 'person_found')
    sp_got = WATCH.speech_since(sp0)
    pi_disp = any('재생(log): dispatch_notice' in ln for ln in pi_lines()[pi0:])
    no_dispatch = 'dispatch_notice' not in sp_got and not pi_disp
    caption(f'출동 음성 고지 없음(경로 B) {"OK" if no_dispatch else "NG"} (speech={sp_got}, pi.log={pi_disp})')
    RESULT['2B'] = bool(ok and no_dispatch)
    delete()
    time.sleep(3)


def demo2a():
    caption('데모 2-A · mmWave 좌표: 거실 구석에 쓰러짐. 관제 화면 데모 버튼이 좌표를 보낸다')
    spawn(*A_FIGURE)
    n0 = len(events())
    sp0, pi0 = WATCH.speech_mark(), len(pi_lines())
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': A_COORD[0], 'y': A_COORD[1]},
                           'ttl': 30})
    caption(f'좌표 ({A_COORD[0]}, {A_COORD[1]}) 수신 → 순찰 멈춤 → 0.7m 접근점으로 이동해 사람 확인')
    ok = emergency_part('2A', n0, 15, 'arrived')
    sp_disp = [m for m in WATCH.speech_since(sp0) if m == 'dispatch_notice']
    new_pi = pi_lines()[pi0:]
    pi_disp = any('재생(log): dispatch_notice' in ln for ln in new_pi)
    disp_ok = sp_disp == ['dispatch_notice'] and pi_disp
    caption(f'출동 음성 고지 1회 {"OK" if disp_ok else "NG"} (speech={sp_disp}, pi.log={pi_disp})')
    for ln in [x for x in new_pi if '재생(log):' in x or '녹화 LED(log):' in x]:
        say('   pi: ' + ln.split(']: ')[-1])
    RESULT['2A'] = bool(ok and disp_ok)
    delete()
    time.sleep(3)


def wall_gap(x, y):
    """로봇 중심에서 칸막이 면(x=0.8 ± 0.075)까지 x 거리 (m). 로봇 반지름 0.22 + 여유 → 0.25 미만이면 문틀에 걸침."""
    return abs(x - 0.8) - 0.075


def door():
    """검증 장면(자동 진행에서 빠짐): 로봇이 거실→침실 문을 지나는 순간 침실 바닥에 인형 →
    응급 중 로봇이 문틀에 걸쳐 서 있지 않은지 (12/13 '벽에 낀' 연출 수정 확인). 통과 = 칸막이와 0.25m 이상"""
    caption('검증 · 문틀: 로봇이 문을 지나는 순간 인형을 놓는다')
    left = 65 - (time.monotonic() - LAST_END[0])
    if left > 0:
        say(f'같은 자리 무시 시간이 끝나길 {left:.0f}초 기다림')
        time.sleep(left)
    at = wait(lambda: (h := hb()) and h['pose'] and 0.45 <= h['pose']['x'] <= 0.75 and abs(h['pose']['y']) < 0.35
              and abs(h['pose']['yaw']) < 1.2 and h, 200, step=0.2)
    if not at:
        say('door 로봇이 문 앞에 안 옴 NG')
        RESULT['door'] = False
        return
    n0 = len(events())
    spawn(*B_FIGURE)
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 120, step=0.5)
    time.sleep(3)
    p = hb()['pose']
    gap = wall_gap(p['x'], p['y'])
    caption(f'응급 {"시작" if st else "없음"}, 로봇 ({p["x"]:.2f}, {p["y"]:.2f}) 칸막이까지 {gap:.2f}m')
    lines = [ln.split('[tb3_robot]: ')[-1] for ln in s5.log_lines() if '[경로 B]' in ln][-4:]
    for ln in lines:
        say('   log: ' + ln)
    ok = bool(st) and gap >= 0.25
    say(f'door {"OK" if ok else "NG"}')
    RESULT['door'] = RESULT.get('door', True) and ok
    if st:
        end_emergency('door')
        LAST_END[0] = time.monotonic()
        wait(lambda: hb() and hb()['mode'] == HOME[0] and hb()['event_id'] is None, 20)
    delete()
    time.sleep(3)


# 활동 미감지 출동 (check_resident, interface G절). 바닥 자리는 벽·침대에서 떨어진 곳 (12/13 배치 조건)
# 둘러보기 지점(room_goals)에서 0.6m 이상 떨어뜨린다: 카메라(0.107m, 세로 41°)는 발밑 약 0.3m 안 바닥을 못 본다
CHECK_FIGURES = {'check': ('lying_side', 1.30, 0.45, 0.0, 0.0),        # 침대 옆 바닥 (침대 경계 20cm·벽 30cm 이상)
                 'check_bed': ('lying_side', 1.775, 0.70, 1.5708, 0.15),  # 침대 위
                 'check_empty': None}                                   # 아무도 없음


def check_scene(scene):
    """활동 미감지 알림 → check_resident → 방 탐색. 기대: 바닥=격상, 침대=furniture·사진 1장, 없음=checked_rooms."""
    tag = {'wake_bed': 'check_bed', 'wake_floor': 'check'}.get(scene, scene)
    if scene != tag:
        caption('모의 기상 로그 14일 주입 · 오늘 아침 활동 미감지')
        if HOME[0] != 'idle' or not wait(lambda: (hb() or {}).get('docked'), 120):
            say('HOME 정차 필요 · DEMO_IDLE=dock 으로 시작하세요')
            RESULT[scene] = False
            return
    else:
        caption({'check': '활동 미감지 · 침실 바닥에 쓰러짐', 'check_bed': '활동 미감지 · 침대에서 자는 중',
                 'check_empty': '활동 미감지 · 집에 아무도 없음'}[tag])
    left = 65 - (time.monotonic() - LAST_END[0])
    if left > 0:
        time.sleep(left)
    fig = CHECK_FIGURES[tag]
    if fig:
        spawn(*fig)
    n0 = len(events())
    if scene == tag:
        post('/mock/command', {'command': 'check_resident', 'ttl': 30})
    else:
        with open(os.path.join(HERE, 'wake_demo.json'), encoding='utf-8') as f:
            data = json.load(f)
        result = post('/mock/wake', dict(data, run_id=uuid.uuid4().hex))
        eligible = result['first_eligible'] or '오전 중 없음'
        caption(f"평균 기상 {result['mean']} · 표준편차 {result['std_min']}분 · 출동 가능 시각 {eligible}")
        for frame in result['frames']:
            label = {'waiting': '관찰 중', 'awake': '활동 확인', 'delayed': '기상 지연 의심'}[frame['state']]
            caption(f"{frame['time']} · 평균 대비 {frame['delay_min']:+}분 · {label}")
        if not result['command_id']:
            say('출동 조건 미충족 · 출동 장면 NG')
            RESULT[scene] = False
            delete()
            return
        caption(f"상태 확인 출동 요청 {result['command_id']}")
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 15, step=0.5)
    if not st:
        say(f'{scene} emergency_started 없음 NG')
        RESULT[scene] = False
        delete()
        return
    e = st[0]
    eid = e['event_id']
    caption(f'출동 = 사고 시작 {eid}: source={e["source"]}, abnormal_type={e["abnormal_type"]}, '
            f'severity={e["severity"]}, target={e["target"]}')
    res = wait(lambda: [x for x in ev_of(eid) if x['type'] in ('person_found', 'person_not_found')], 200, step=0.5)
    r = res[0] if res else {}
    caption(f'{r.get("type")}: evidence={r.get("evidence")} detail={r.get("detail")} room={r.get("room")}')
    ended = False
    if tag == 'check':
        ok, ended = floor_report(eid, ev_of, stream_path, caption, INTERACTIVE, VIDEO_HOLD_SEC)
    elif tag == 'check_bed':
        done = wait(lambda: [x for x in ev_of(eid) if x['type'] == 'capture_done'], 60, step=1.0)
        time.sleep(15)
        # 근거만 갱신(자세 unknown → lying)은 괜찮다. severity 가 emergency 로 바뀌면 NG (침대는 격상하지 않음)
        up = [x for x in ev_of(eid) if x['type'] == 'assessment_updated' and x['severity'] == 'emergency']
        total = (done[0].get('detail') or {}).get('total') if done else None
        caption(f'사진 {total}장, 격상 {"있음(NG)" if up else "없음"}')
        ok = (r.get('type') == 'person_found' and (r.get('evidence') or {}).get('surface') == 'furniture'
              and bool(done) and total == 1 and not up)
    else:
        ok = r.get('type') == 'person_not_found' and (r.get('detail') or {}).get('checked_rooms') == ['living', 'bedroom']
    if scene == 'wake_bed':
        pause('상태 확인 완료 · 응급 해제 후 HOME 복귀')
    if not ended and not any(x['type'] == 'emergency_ended' for x in ev_of(eid)):
        end_emergency(tag)
    LAST_END[0] = time.monotonic()
    back = wait(lambda: hb() and hb()['mode'] == HOME[0] and hb()['event_id'] is None, 20)
    seq = [x['type'] for x in ev_of(eid)]
    caption(f'이벤트: {" → ".join(seq)}')
    # interface H절: 바닥 발견 때만 송출. 침대·빈집은 영상 없음
    sw = [x['type'] for x in stream_events(eid)]
    want = ['person_found'] if tag == 'check' else []
    caption(f'영상 송출 시작 이벤트: {sw or "없음"} (기대 {want or "없음"})')
    RESULT[scene] = bool(ok and back and sw == want and seq[-1] == 'emergency_ended' and e['abnormal_type'] == 'unresponsive'
                       and e['source'] == 'activity_alarm')
    say(f'{scene} {"OK" if RESULT[scene] else "NG"}')
    if fig:
        delete()
    time.sleep(3)


def main():
    global WATCH
    only = sys.argv[1].split(',') if len(sys.argv) > 1 else ['1', '2B', '2A']
    s5.OUT.clear()
    rclpy.init()
    WATCH = _TopicWatch()
    spin_th = threading.Thread(target=rclpy.spin, args=(WATCH,), daemon=True)
    spin_th.start()
    def ready():
        try:
            h = hb()                     # 순찰 운영은 patrol 이 될 때, 독 운영은 docked 가 될 때 (NAV2 준비 전엔 둘 다 idle)
            return h and (h['mode'] == 'patrol' or h.get('docked'))
        except OSError:                  # Mock 서버가 아직 안 뜸 (demo.sh up 진행 중)
            return False
    if not ready():
        say('로봇 순찰 시작(독 운영이면 독 정차)을 기다리는 중... (demo.sh up 이 끝나야 함, 최대 4분)')
    ok = wait(ready, 240, step=1.0)
    if not ok:
        say('준비 안 됨: 먼저 bash tools/sim/demo.sh up (다른 터미널에서 돌고 있으면 끝날 때까지 기다림)')
        sys.exit(1)
    HOME[0] = 'idle' if hb().get('docked') else 'patrol'
    wait(lambda: WATCH.count_publishers('/tb3/speech') >= 1 and WATCH.count_publishers('/tb3/rec_led') >= 1,
         5.0, step=0.1)
    say(f'로봇 {"순찰" if HOME[0] == "patrol" else "독 대기 운영"} 중 OK')
    names = {'1': '데모 1 평상시', '2B': '데모 2-B 순찰 중 발견', '2A': '데모 2-A mmWave 좌표', 'door': '검증 문틀',
             'dock': '독 대기 → 출동 → 복귀', 'med': '복약 배달 (전달·미발견)',
             'check': '활동 미감지 바닥', 'check_bed': '활동 미감지 침대', 'check_empty': '활동 미감지 빈집'}
    names.update(occluded='책장 뒤 낙상자 재탐색', wake_bed='기상 지연 · 침대', wake_floor='기상 지연 · 바닥')
    for i, tag in enumerate(only):
        if i > 0:
            pause(f'다음 장면: {names[tag]}')
        if tag.startswith('check') or tag in ('wake_bed', 'wake_floor'):
            check_scene(tag)
        else:
            {'1': demo1, '2B': demo2b, '2A': demo2a, 'door': door, 'dock': dock_scene, 'med': med_scene, 'occluded': occluded_scene}[tag]()
    say(f'=== 결과 {RESULT}')
    with open(os.path.join(s5.S, 'demo_scenario.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(s5.OUT) + '\n')
    rclpy.try_shutdown()
    spin_th.join(timeout=2.0)
    WATCH.destroy_node()


if __name__ == '__main__':
    main()

"""Step 5 Gazebo 통합 시험 드라이버 (WSL 에서 실행, sim+nav+vision+mock+robot 이 떠 있는 상태).

장면
  A   경로 A: simulate_mmwave → emergency_started 2초 이내, 접근 출발, 응급 중 다른 명령 busy_emergency, end_emergency
  B1  침대 위 누움 → 신고 안 함
  B3  바닥 누움인데 계속 움직임(못 일어나 버둥댐) → 약 60초 뒤 suspected (12/13 결정 12번, 예전엔 dismiss)
  B5  바닥 누움 → 그 자리에서 일어섬(서 있는 마네킹으로 교체) → 자세 회복 dismiss, 신고 없음
  B2  바닥 누움 정지 → emergency_started(robot_camera, evidence) → end_emergency
  B4  머리가 카메라 쪽 누움 → 다시 보기(능동 인지) → 신고
"""
import importlib.util
import json
import os
import math
import subprocess
import sys
import time
import urllib.request

from ament_index_python.packages import get_package_share_directory

S = os.environ.get('TB3_SIM_OUT', os.path.expanduser('~/tb3_sim_out'))
ROBOT_LOG = f'{S}/ros_logs/robot.log'
MOCK = os.environ.get('TB3_SIM_MOCK', 'http://127.0.0.1:8080')
OUT = []
T0 = time.monotonic()


def say(msg):
    line = f'[{time.monotonic() - T0:6.1f}s] {msg}'
    print(line, flush=True)
    OUT.append(line)


def get(path):
    with urllib.request.urlopen(MOCK + path, timeout=3) as r:
        return json.loads(r.read())


def post(path, obj):
    req = urllib.request.Request(MOCK + path, data=json.dumps(obj).encode(), method='POST',
                                 headers={'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=3) as r:
        return json.loads(r.read())


def hb():
    return get('/mock/status')['last_heartbeat']


def events():
    return [e['body'] | {'_lat': e.get('latency_from_command_sec')} for e in get('/mock/events')]


def cmd_state(cid):
    for c in get('/mock/status')['commands']:
        if c['command_id'] == cid:
            return c
    return None


def wait(cond, sec, step=0.25):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        r = cond()
        if r:
            return r
        time.sleep(step)
    return None


def log_lines():
    with open(ROBOT_LOG, encoding='utf-8', errors='replace') as f:
        return f.read().splitlines()


def mark():
    return len(log_lines())


def new_logs(since, pat=('[경로 B]', '[정책]', '응급', '[경로 A]', '명령')):
    return [ln.split('] ', 2)[-1][:200] for ln in log_lines()[since:] if any(p in ln for p in pat)]


# ---------------------------------------------------------------- 마네킹
_spec = importlib.util.spec_from_file_location(
    'sf', os.path.join(get_package_share_directory('tb3_home'), 'launch', 'spawn_figure.launch.py'))
SF = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(SF)


def delete(name='figure'):
    subprocess.run(['ros2', 'service', 'call', '/delete_entity', 'gazebo_msgs/srv/DeleteEntity',
                    f'{{name: {name}}}'], capture_output=True, timeout=30)


def spawn(pose, x, y, yaw, z=0.0, name='figure'):
    r = subprocess.run(['ros2', 'launch', 'tb3_home', 'spawn_figure.launch.py', f'pose:={pose}', f'x:={x}',
                        f'y:={y}', f'yaw:={yaw}', f'z:={z}', f'name:={name}'],
                       capture_output=True, text=True, timeout=90)
    ok = 'Successfully spawned' in r.stdout + r.stderr
    say(f'마네킹 {pose} ({x}, {y}) yaw={yaw} z={z} → {"OK" if ok else "실패"}')
    return ok


def move(pose, x, y, yaw, z=0.0, name='figure'):
    ox, oy, oz, r, p, yw = SF.figure_pose(pose, x, y, yaw)
    subprocess.run(['gz', 'model', '-m', name, '-x', f'{ox:.4f}', '-y', f'{oy:.4f}', '-z', f'{oz + z + 0.001:.4f}',
                    '-R', f'{r:.4f}', '-P', f'{p:.4f}', '-Y', f'{yw:.4f}'], capture_output=True, timeout=10)


def end_emergency(tag):
    c = post('/mock/command', {'command': 'end_emergency', 'event_id': 'current', 'ttl': 30})
    st = wait(lambda: (cmd_state(c['command_id']) or {}).get('state') in ('completed', 'failed') and
              cmd_state(c['command_id']), 10)
    ok = wait(lambda: hb()['mode'] in ('patrol', 'idle'), 10)
    say(f'{tag} end_emergency → {st and st["state"]} {st and st["error"]}, mode={hb()["mode"]} '
        f'event_id={hb()["event_id"]} {"OK" if ok else "NG"}')


RESULT = {}


# ---------------------------------------------------------------- A
def scene_a():
    say('=== A: 경로 A simulate_mmwave (1.5, 0.0)')
    m = mark()
    n0 = len(events())
    c = post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': 1.5, 'y': 0.0}, 'ttl': 30})
    ev = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    e = ev[0] if ev else None
    if not e:
        say('A emergency_started 없음 NG')
        RESULT['A'] = False
        return
    say(f'A emergency_started {e["message_id"]} source={e["source"]} severity={e["severity"]} target={e["target"]} '
        f'evidence={e["evidence"]} 명령→수신 {e["_lat"]}s')
    h = wait(lambda: hb()['mode'] == 'emergency' and hb()['event_id'] == e['event_id'] and hb(), 5)
    say(f'A heartbeat mode={h and h["mode"]} event_id={h and h["event_id"]} nav={h and h["nav_state"]}')
    st = wait(lambda: (cmd_state(c['command_id']) or {}).get('state') in ('completed', 'failed') and
              cmd_state(c['command_id']), 10)
    say(f'A 명령 결과 {st and st["state"]} {st and st["error"]}')
    # 응급 중 다른 명령
    c2 = post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': 0.0, 'y': 0.0}, 'ttl': 30})
    st2 = wait(lambda: (cmd_state(c2['command_id']) or {}).get('state') in ('completed', 'failed') and
               cmd_state(c2['command_id']), 10)
    say(f'A 응급 중 두 번째 simulate_mmwave → {st2 and st2["state"]} ({st2 and st2["error"]})')
    arrived = wait(lambda: hb()['nav_state'] in ('arrived', 'failed') and hb(), 40)
    p = arrived and arrived['pose']
    dist = p and math.hypot(p['x'] - 1.5, p['y'] - 0.0)
    say(f'A 접근 {arrived and arrived["nav_state"]} pose={p} 목표 좌표까지 {dist and round(dist, 2)}m')
    for ln in new_logs(m):
        say('   log: ' + ln)
    end_emergency('A')
    RESULT['A'] = bool(e and e['_lat'] is not None and e['_lat'] <= 2.0 and h and st2 and
                       st2['error'] == 'busy_emergency')


def wait_patrol_events(sec, n0):
    """sec 동안 emergency_started 가 오면 반환."""
    return wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], sec, step=0.5)


def scene_b1():
    say('=== B1: 침대 위 누움 (신고 안 해야 함)')
    spawn('lying_side', 1.775, 0.70, 1.5708, z=0.15)
    m, n0 = mark(), len(events())
    ev = wait_patrol_events(70, n0)
    say(f'B1 70초 동안 emergency_started {"있음 NG" if ev else "없음 OK"}')
    for ln in new_logs(m):
        say('   log: ' + ln)
    RESULT['B1'] = not ev
    delete()


def scene_b3():
    say('=== B3: 바닥 누움 + 계속 움직임 (못 일어남 → 약 60초 뒤 suspected)')
    X, Y, YAW = 1.85, -0.45, math.pi
    spawn('lying_side', X, Y, YAW)
    m, n0 = mark(), len(events())
    watching = wait(lambda: any('lying_watch_stillness' in ln for ln in log_lines()[m:]), 240, step=0.3)
    if not watching:
        for ln in new_logs(m):
            say('   log: ' + ln)
        say('B3 누움 확정·정지 관찰 단계까지 못 감 NG')
        RESULT['B3'] = False
        delete()
        return
    t0 = time.monotonic()
    ev, i = [], 0
    while time.monotonic() - t0 < 110 and not ev:
        # 버둥대기: 정지 10초가 이어지지 않게 계속 흔든다
        move('lying_side', X + (0.04 if i % 2 else -0.04), Y + (0.05 if i % 2 else -0.05), YAW + (0.3 if i % 2 else -0.3))
        i += 1
        time.sleep(0.4)
        ev = [e for e in events()[n0:] if e['type'] == 'emergency_started']
    move('lying_side', X, Y, YAW)
    took = time.monotonic() - t0
    dis = [ln for ln in new_logs(m) if 'dismiss' in ln]
    for ln in new_logs(m):
        say('   log: ' + ln)
    sev = ev[0].get('severity') if ev else None
    act = (ev[0].get('evidence') or {}).get('activity') if ev else None
    say(f'B3 결과: 흔들기 {took:.1f}s 뒤 emergency_started={"있음" if ev else "없음 NG"} severity={sev} '
        f'activity={act} dismiss={dis[-1:]}')
    RESULT['B3'] = bool(ev) and sev == 'suspected' and not dis and \
        any('lying_on_floor_cannot_get_up' in ln for ln in new_logs(m))
    if ev:
        end_emergency('B3')
    delete()


def scene_b5():
    say('=== B5: 바닥 누움 → 그 자리에서 일어섬 → 자세 회복 dismiss (신고 없음)')
    X, Y, YAW = 1.85, -0.45, math.pi
    # 선 마네킹은 미리 벽 밖에 두었다가 순간 이동 (spawn 은 몇 초 걸려 정지 10초 안에 못 바꿀 수 있음)
    spawn('standing', 9.0, 9.0, 0.0, name='figure_up')
    spawn('lying_side', X, Y, YAW)
    m, n0 = mark(), len(events())
    watching = wait(lambda: any('lying_watch_stillness' in ln for ln in log_lines()[m:]), 240, step=0.3)
    if not watching:
        for ln in new_logs(m):
            say('   log: ' + ln)
        say('B5 누움 확정 관찰 단계까지 못 감 NG')
        RESULT['B5'] = False
        delete()
        delete('figure_up')
        return
    # 정지 10초가 차기 전에 일어선다: 선 마네킹을 먼저 옮기고 누운 마네킹을 치운다 (사람이 사라지는 틈 없이)
    move('standing', X, Y, YAW, name='figure_up')
    move('lying_side', 9.0, -9.0, YAW)
    say('B5 누운 마네킹 → 선 마네킹으로 교체')
    done = wait(lambda: any('dismiss' in ln or '응급 시작' in ln for ln in log_lines()[m:]), 30, step=0.3)
    ev = [e for e in events()[n0:] if e['type'] == 'emergency_started']
    for ln in new_logs(m):
        say('   log: ' + ln)
    rec = any('posture_recovered' in ln for ln in new_logs(m))
    say(f'B5 결과: emergency_started {"있음 NG" if ev else "없음"}, posture_recovered={rec}')
    RESULT['B5'] = bool(done) and not ev and rec
    if ev:
        end_emergency('B5')
    delete()
    delete('figure_up')


def scene_b2():
    say('=== B2: 바닥 누움 정지 (신고해야 함)')
    t_spawn = time.monotonic()
    spawn('lying_side', 1.85, -0.45, math.pi)
    m, n0 = mark(), len(events())
    ev = wait_patrol_events(240, n0)
    for ln in new_logs(m):
        say('   log: ' + ln)
    if not ev:
        say('B2 emergency_started 없음 NG')
        RESULT['B2'] = False
        delete()
        return
    e = ev[0]
    stop = [ln for ln in log_lines()[m:] if '정지·관찰' in ln or '다가가서 관찰' in ln]
    say(f'B2 emergency_started {e["message_id"]} source={e["source"]} severity={e["severity"]} room={e["room"]} '
        f'target={e["target"]} evidence={e["evidence"]} (배치 후 {time.monotonic() - t_spawn:.0f}s)')
    h = wait(lambda: hb()['mode'] == 'emergency' and hb(), 4) or hb()
    say(f'B2 heartbeat mode={h["mode"]} event_id={h["event_id"]} person={h["person"]}')
    tgt = e['target']
    err = tgt and math.hypot(tgt['x'] - 1.85, tgt['y'] - (-0.45))
    say(f'B2 사람 위치 추정 오차(몸 중심 기준) {err and round(err, 2)}m')
    RESULT['B2'] = (e['source'] == 'robot_camera' and e['evidence'] and e['evidence']['posture'] == 'lying'
                    and h['mode'] == 'emergency' and h['event_id'] == e['event_id'] and bool(stop))
    end_emergency('B2')
    n1 = len(events())
    ev2 = wait_patrol_events(40, n1)
    say(f'B2 종료 후 40초 재신고 {"있음 NG" if ev2 else "없음 OK"}')
    delete()


def scene_b4():
    say('=== B4: 머리가 로봇 쪽 누움(거실 순찰 경로 정면) → 다시 보기 → 신고')
    spawn('lying_side', -0.75, 0.0, 0.0)
    m, n0 = mark(), len(events())
    ev = wait_patrol_events(300, n0)
    for ln in new_logs(m):
        say('   log: ' + ln)
    repo = [ln for ln in new_logs(m) if '다시 보기' in ln]
    if ev:
        e = ev[0]
        say(f'B4 emergency_started {e["message_id"]} evidence={e["evidence"]} target={e["target"]}')
    say(f'B4 결과: 다시 보기 {len(repo)}줄, 신고 {"있음" if ev else "없음"}')
    RESULT['B4'] = bool(ev) and bool(repo)
    if ev:
        end_emergency('B4')
    delete()


if __name__ == '__main__':
    # A 는 끝에 (종료 뒤 무시 구역이 침실 마네킹 자리를 덮음). B5·B3·B2 는 같은 자리
    # (시뮬은 sim_overrides.yaml 로 종료 뒤 무시 60초. 장면 사이 순찰 한 바퀴면 풀림)
    scenes = sys.argv[1].split(',') if len(sys.argv) > 1 else ['B1', 'B5', 'B3', 'B4', 'B2', 'A']
    ok = wait(lambda: hb() and hb()['mode'] == 'patrol', 120, step=1.0)
    say(f'로봇 순찰 시작 {"OK" if ok else "NG"}')
    for sc in scenes:
        try:
            {'A': scene_a, 'B1': scene_b1, 'B3': scene_b3, 'B2': scene_b2, 'B4': scene_b4, 'B5': scene_b5}[sc]()
        except Exception as ex:  # noqa: BLE001
            say(f'{sc} 예외: {ex!r}')
            RESULT[sc] = False
    say(f'=== 결과 {RESULT}')
    with open(f'{S}/step5_result.txt', 'w', encoding='utf-8') as f:
        f.write('\n'.join(OUT) + '\n')
    with open(f'{S}/step5_events.json', 'w', encoding='utf-8') as f:
        json.dump(get('/mock/events'), f, ensure_ascii=False, indent=1)

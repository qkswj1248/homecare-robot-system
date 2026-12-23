"""Step 7 Gazebo 통합 시험 드라이버 (step7_sim_run.sh 가 sim+nav+vision+mock(--state-file)+robot 을 띄운 상태에서).

장면
  SV    서버를 끈 채 응급 발생(경로 B 바닥 누움) → 10초 더 꺼 둠 → 서버 재시작(상태 파일로 이어서)
        → 큐에 쌓인 이벤트가 순서대로 빠짐없이 도착, 같은 message_id 중복 저장 없음, 사진도 도착
  D30   응급 중(경로 A) 30초 끊김(Mock 장애 주입 refuse = 와이파이 끊김) → 서버 판정 '연결 확인 중'(10초)·'응답 없음'(30초)
        → 복구 후 이벤트·사진 모두 도착
  RS    응급 중 이벤트·사진 서버가 503 → 로봇 프로세스 재시작 → boot_id 바뀜, 큐에 남은 이벤트·사진 재전송
        → 같은 event_id 로 응급을 이어 감(assessment_updated robot_restarted, 다시 접근·확인, 사진은 다시 안 찍음)
        → end_emergency 성공 (12/13 설계 결정 10번. 예전엔 순찰로 돌아가 end_emergency 가 not_in_emergency)
  LOOP  응급 흐름 전체(simulate_mmwave → 접근 → 사람 확인 → 사진 → end_emergency → 순찰 복귀) N회 (기본 10)
공통 검사: 사고별 message_id 가 -01 부터 빈 번호 없이 이어짐, 서버 event_log 에 같은 message_id 가 두 번 없음
"""
import importlib.util
import math
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('s5', os.path.join(HERE, 'step5_sim_test.py'))
s5 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s5)
say, get, post, hb, events, wait, mark, new_logs, spawn, delete, end_emergency = (
    s5.say, s5.get, s5.post, s5.hb, s5.events, s5.wait, s5.mark, s5.new_logs, s5.spawn, s5.delete, s5.end_emergency)
S = s5.S
RESULT = {}
LOGS = f'{S}/ros_logs'
MOCK_CMD = ['python3', '-u', os.path.join(HERE, '..', '..', 'mock_server', 'mock_server.py'), '--quiet', '30',
            '--log', f'{S}/step7_hb.jsonl', '--capture-dir', f'{S}/captures', '--state-file', f'{S}/mock_state.json']


def bg(*args):
    subprocess.run(['bash', os.path.join(HERE, 'bg.sh'), *args], capture_output=True, timeout=60)


def alive():
    try:
        get('/mock/status')
        return True
    except OSError:
        return False


def ev_of(eid, typ=None):
    return [e for e in events() if e['event_id'] == eid and (typ is None or e['type'] == typ)]


def caps(eid):
    return [c for c in get('/mock/captures') if c['event_id'] == eid]


def check_ids(tag, eid):
    """message_id 가 -01 부터 연속, 중복 저장 없음 → (ok, 설명)"""
    mids = [e['message_id'] for e in ev_of(eid)]
    nums = [int(m.rsplit('-', 1)[1]) for m in mids]
    contiguous = nums == list(range(1, len(nums) + 1))
    unique = len(set(mids)) == len(mids)
    st = get('/mock/status')
    say(f'{tag} {eid} 이벤트 {len(mids)}개 {" → ".join(e["type"] for e in ev_of(eid))}')
    say(f'{tag} message_id 연속 {"OK" if contiguous else "NG " + str(nums)}, 중복 저장 {"없음 OK" if unique else "있음 NG"}'
        f' (서버가 받은 중복 재전송: 이벤트 {st["duplicates"]["events"]}·사진 {st["duplicates"]["captures"]})')
    return contiguous and unique


def check_caps(tag, eid):
    cd = ev_of(eid, 'capture_done')
    cl = caps(eid)
    total = cd[0]['detail']['total'] if cd else None
    say(f'{tag} 사진 도착 {len(cl)}장, capture_done total={total}')
    return bool(cd) and total == len(cl)


def end_and_wait(tag):
    end_emergency(tag)
    return wait(lambda: hb() and hb()['mode'] == 'patrol' and hb()['event_id'] is None, 15)


# ---------------------------------------------------------------- SV: 서버 꺼진 채 응급 → 서버 재시작
def scene_sv():
    say('=== SV: 서버를 끈 채 경로 B 응급 발생 → 서버 재시작')
    n_before = len(get('/mock/events'))
    bg('stop', 'mock')
    say(f'Mock 서버 끔 (응답 {"있음 NG" if alive() else "없음 OK"})')
    m = mark()
    spawn('lying_side', 1.85, -0.45, math.pi)
    started = wait(lambda: any('응급 시작' in ln for ln in s5.log_lines()[m:]), 300, step=1.0)
    if not started:
        say('SV 로봇이 응급을 시작하지 않음 NG')
        RESULT['SV'] = False
        bg('start', 'mock', *MOCK_CMD)
        delete()
        return
    eid = next(ln for ln in s5.log_lines()[m:] if '응급 시작' in ln).split('응급 시작 ')[1].split()[0]
    say(f'SV 로봇 응급 시작 {eid} (서버 꺼짐) → 10초 더 꺼 둠')
    time.sleep(10)
    q = [ln.split('] ', 2)[-1][:120] for ln in s5.log_lines()[m:] if '전송 실패' in ln]
    say(f'SV 끊긴 동안 로봇 로그: 전송 실패 {len(q)}줄, 예: {q[-1] if q else "-"}')
    shutil.copy(f'{LOGS}/mock.log', f'{LOGS}/mock_before_restart.log')
    bg('start', 'mock', *MOCK_CMD)
    ok = wait(alive, 15)
    restored = len(get('/mock/events')) if ok else -1
    say(f'Mock 서버 재시작 {"OK" if ok else "NG"}, 상태 파일로 이어받은 이벤트 {restored}개 (끄기 전 {n_before})')
    st = wait(lambda: ev_of(eid, 'emergency_started'), 30, step=0.5)
    t_st = time.monotonic()
    done = wait(lambda: ev_of(eid, 'capture_done'), 120, step=1.0)
    say(f'SV 재시작 후 emergency_started 도착 {"OK" if st else "NG"}, capture_done {"OK" if done else "NG"} '
        f'({time.monotonic() - t_st:.0f}s)')
    ids_ok = check_ids('SV', eid)
    caps_ok = check_caps('SV', eid)
    first = ev_of(eid)[0]['type'] if ev_of(eid) else None
    RESULT['SV'] = bool(st and done and ids_ok and caps_ok and first == 'emergency_started' and restored == n_before)
    end_and_wait('SV')
    delete()


# ---------------------------------------------------------------- D30: 응급 중 30초 끊김
def scene_d30():
    say('=== D30: 경로 A 응급 중 30초 끊김 (와이파이 끊김 흉내)')
    spawn('lying_side', 1.6, -0.45, math.pi)
    n0 = len(events())
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': 1.6, 'y': -0.45}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        say('D30 emergency_started 없음 NG')
        RESULT['D30'] = False
        delete()
        return
    eid = st[0]['event_id']
    post('/mock/fault', {'mode': 'refuse', 'sec': 30})
    t0 = time.monotonic()
    links = []
    while time.monotonic() - t0 < 33:
        lk = get('/mock/status')['link']
        if not links or links[-1][1] != lk:
            links.append((round(time.monotonic() - t0, 1), lk))
        time.sleep(0.5)
    say(f'D30 서버 판정 변화: {links}')
    got_during = [e['type'] for e in ev_of(eid)]
    done = wait(lambda: ev_of(eid, 'capture_done'), 120, step=1.0)
    recovered = wait(lambda: get('/mock/status')['link'] == 'ok', 10)
    say(f'D30 끊긴 동안 서버가 받은 이벤트 {got_during}, 복구 {"OK" if recovered else "NG"}, '
        f'capture_done {"OK" if done else "NG"}')
    ids_ok = check_ids('D30', eid)
    caps_ok = check_caps('D30', eid)
    states = [lk for _, lk in links]
    end_and_wait('D30')
    delete()
    # 서버 재시작 뒤에도 받은 기록이 남아 같은 message_id 를 중복 저장하지 않는지 (상태 파일)
    n_ev, n_cap = len(get('/mock/events')), len(get('/mock/captures'))
    bg('stop', 'mock')
    bg('start', 'mock', *MOCK_CMD)
    up = wait(alive, 15)
    kept = up and (len(get('/mock/events')), len(get('/mock/captures'))) == (n_ev, n_cap)
    say(f'D30 서버 재시작: 이벤트 {n_ev}개·사진 {n_cap}장 → {"그대로 OK" if kept else "NG"}')
    RESULT['D30'] = bool(done and ids_ok and caps_ok and 'checking' in states and 'lost' in states and recovered
                         and kept)


# ---------------------------------------------------------------- RS: 로봇 재시작
def scene_rs():
    say('=== RS: 응급 중 서버 503 → 로봇 프로세스 재시작 → 같은 응급 이어 가기')
    spawn('lying_side', 1.6, -0.45, math.pi)
    n0 = len(events())
    boot0 = hb()['boot_id']
    m = mark()
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': 1.6, 'y': -0.45}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        say('RS emergency_started 없음 NG')
        RESULT['RS'] = False
        delete()
        return
    eid = st[0]['event_id']
    post('/mock/fault', {'mode': '503', 'sec': 600, 'paths': ['events', 'captures']})
    queued = wait(lambda: any(f'이벤트 capture_done {eid}' in ln for ln in s5.log_lines()[m:]), 150, step=1.0)
    time.sleep(3)
    pend = [ln.split('] ', 2)[-1][:100] for ln in s5.log_lines()[m:] if '[큐 ' in ln]
    say(f'RS 로봇 큐에 capture_done 까지 쌓임 {"OK" if queued else "NG"}, 서버 도착 {[e["type"] for e in ev_of(eid)]}'
        f', 로그 예: {pend[-1] if pend else "-"}')
    shutil.copy(s5.ROBOT_LOG, f'{LOGS}/robot_before_restart.log')
    bg('stop', 'robot')
    say('RS 로봇 프로세스 종료 (마네킹은 그대로)')
    bg('start', 'robot', 'ros2', 'launch', 'tb3_core', 'robot.launch.py', 'extra_params:=' + os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sim_overrides.yaml'))
    new_boot = wait(lambda: hb() and hb()['boot_id'] != boot0 and hb(), 60, step=1.0)
    say(f'RS 로봇 재시작: boot_id {boot0} → {new_boot and new_boot["boot_id"]} seq={new_boot and new_boot["seq"]} '
        f'mode={new_boot and new_boot["mode"]}')
    resumed = wait(lambda: hb()['boot_id'] != boot0 and hb()['mode'] == 'emergency' and hb()['event_id'] == eid, 90)
    say(f'RS 재시작 뒤 같은 응급 {eid} 이어 감 {"OK" if resumed else "NG"}')
    resend = [ln.split('] ', 2)[-1][:160] for ln in s5.log_lines() if '재전송 큐' in ln or '이어 감' in ln]
    say(f'RS 재시작 로그: {resend}')
    time.sleep(5)
    post('/mock/fault', {'mode': 'none', 'sec': 0})
    restarted = wait(lambda: [e for e in ev_of(eid, 'assessment_updated')
                              if (e.get('detail') or {}).get('reason') == 'robot_restarted'], 60, step=1.0)
    refound = wait(lambda: len(ev_of(eid, 'person_found')) >= 2, 120, step=1.0)
    say(f'RS assessment_updated(robot_restarted) {"OK" if restarted else "NG"}, 다시 접근해 person_found '
        f'{"OK" if refound else "NG"} (person_found {len(ev_of(eid, "person_found"))}개)')
    capsok = wait(lambda: check_caps_quiet(eid), 60, step=1.0)
    one_done = len(ev_of(eid, 'capture_done')) == 1
    ended = end_and_wait('RS')
    fin = wait(lambda: ev_of(eid, 'emergency_ended'), 30, step=1.0)
    ids_ok = check_ids('RS', eid)
    caps_ok = check_caps('RS', eid)
    say(f'RS capture_done 1개(다시 안 찍음) {"OK" if one_done else "NG"}, end_emergency → 순찰 복귀 '
        f'{"OK" if ended else "NG"}, emergency_ended 도착 {"OK" if fin else "NG"}')
    RESULT['RS'] = bool(queued and new_boot and resumed and restarted and refound and capsok and one_done
                        and ended and fin and ids_ok and caps_ok)
    delete()


def check_caps_quiet(eid):
    cd = ev_of(eid, 'capture_done')
    return bool(cd) and cd[0]['detail']['total'] == len(caps(eid))


# ---------------------------------------------------------------- LOOP: 전체 흐름 N회
TARGETS = [(1.6, -0.45), (-0.5, 0.5)]


def loop_once(i):
    x, y = TARGETS[i % len(TARGETS)]
    spawn('lying_side', x, y, math.pi if x > 0.8 else 0.0)
    n0 = len(events())
    t0 = time.monotonic()
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': x, 'y': y}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        delete()
        return False, 'emergency_started 없음'
    eid = st[0]['event_id']
    done = wait(lambda: ev_of(eid, 'capture_done') or ev_of(eid, 'person_not_found'), 150, step=1.0)
    types = [e['type'] for e in ev_of(eid)]
    capsok = wait(lambda: check_caps_quiet(eid), 15, step=0.5)
    ended = end_and_wait(f'LOOP{i + 1}')
    time.sleep(1)
    types = [e['type'] for e in ev_of(eid)]
    nums = [int(e['message_id'].rsplit('-', 1)[1]) for e in ev_of(eid)]
    ok = bool(done and 'person_found' in types and capsok and ended and types[-1] == 'emergency_ended'
              and nums == list(range(1, len(nums) + 1)))
    delete()
    return ok, f'{eid} ({x},{y}) {time.monotonic() - t0:.0f}s 사진 {len(caps(eid))}장 {" → ".join(types)}'


def scene_loop(n=10):
    say(f'=== LOOP: 응급 흐름 전체 {n}회')
    oks = 0
    for i in range(n):
        try:
            ok, why = loop_once(i)
        except Exception as ex:  # noqa: BLE001
            ok, why = False, repr(ex)
        oks += ok
        say(f'LOOP {i + 1}/{n} {"OK" if ok else "NG"}: {why}')
        time.sleep(3)
    say(f'LOOP 성공 {oks}/{n}')
    RESULT['LOOP'] = oks >= math.ceil(n * 0.9)
    RESULT['LOOP_n'] = f'{oks}/{n}'


if __name__ == '__main__':
    scenes = sys.argv[1].split(',') if len(sys.argv) > 1 else ['SV', 'D30', 'RS', 'LOOP']
    ok = wait(lambda: hb() and hb()['mode'] == 'patrol', 120, step=1.0)
    say(f'로봇 순찰 시작 {"OK" if ok else "NG"}')
    for sc in scenes:
        try:
            if sc.startswith('LOOP'):
                scene_loop(int(sc[4:] or 10))
            else:
                {'SV': scene_sv, 'D30': scene_d30, 'RS': scene_rs}[sc]()
        except Exception as ex:  # noqa: BLE001
            say(f'{sc} 예외: {ex!r}')
            RESULT[sc] = False
        time.sleep(3)
    say(f'=== 결과 {RESULT}')
    with open(f'{S}/step7_result.txt', 'w', encoding='utf-8') as f:
        f.write('\n'.join(s5.OUT) + '\n')

"""Step 6 Gazebo 통합 시험 드라이버 (step6_sim_run.sh 가 sim+nav+vision+mock+robot(+MediaMTX) 을 띄운 상태에서).

장면
  A6  경로 A + 사람 있음: 마네킹(바닥 누움) 좌표로 simulate_mmwave → arrived → person_found(evidence) → 사진(첫 장은
      emergency_started ACK 뒤) → capture_done → end_emergency
  AN  경로 A + 사람 없음: 빈 좌표 → arrived → 360° 탐색 → 반경 1m 접근점 2곳 → person_not_found
  B6  경로 B: 바닥 누움 → emergency_started(robot_camera) → person_found → 사진 → capture_done
공통: 응급 중 영상 송출(stream_id 가 있으면 MediaMTX 경로가 살아 있는지), 사진 meta·640x480 검사는 Mock 서버가
"""
import importlib.util
import json
import math
import os
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('s5', os.path.join(HERE, 'step5_sim_test.py'))
s5 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s5)
say, get, post, hb, events, wait, mark, new_logs, spawn, delete, end_emergency = (
    s5.say, s5.get, s5.post, s5.hb, s5.events, s5.wait, s5.mark, s5.new_logs, s5.spawn, s5.delete, s5.end_emergency)
S = s5.S
RESULT = {}
MTX_API = os.environ.get('MTX_API', 'http://127.0.0.1:9997')


def ev_of(eid, typ=None):
    return [e for e in events() if e['event_id'] == eid and (typ is None or e['type'] == typ)]


def caps(eid):
    return [c for c in get('/mock/captures') if c['event_id'] == eid]


def stream_alive(sid):
    """MediaMTX API: 경로에 송출자가 붙어 있는지 (MediaMTX 가 없으면 None)."""
    try:
        with urllib.request.urlopen(f'{MTX_API}/v3/paths/list', timeout=2) as r:
            items = json.loads(r.read()).get('items', [])
    except OSError:
        return None
    return any(it.get('name') == sid and it.get('ready') for it in items)


def report_flow(tag, eid, m):
    for ln in new_logs(m, pat=('[응급', '사진', '[영상]', '[경로')):
        say('   log: ' + ln)
    seq = [f'{e["type"]}' for e in ev_of(eid)]
    say(f'{tag} 이벤트 순서: {" → ".join(seq)}')
    for c in caps(eid):
        d = c['detection']
        say(f'{tag} 사진 seq={c["seq"]} {c["bytes"] // 1024}KB {c["size"]} conf={d["confidence"]} bbox={d["bbox"]} '
            f'room={c["room"]} 응급 시작 후 {c["since_started_sec"]}s')
    return seq


def check_stream(tag, start):
    sid = (start.get('detail') or {}).get('stream_id')
    if not sid:
        say(f'{tag} 영상: stream_id 없음 (ffmpeg 미설치 → 송출 안 함)')
        return None
    alive = wait(lambda: stream_alive(sid), 15)
    say(f'{tag} 영상: stream_id={sid} MediaMTX 경로 {"송출 중 OK" if alive else "없음 NG" if alive is False else "확인 불가"}')
    return alive


def scene_a6():
    say('=== A6: 경로 A + 마네킹 (침실 바닥 누움 (1.6, -0.45))')
    spawn('lying_side', 1.6, -0.45, math.pi)
    m, n0 = mark(), len(events())
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': 1.6, 'y': -0.45}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        say('A6 emergency_started 없음 NG')
        RESULT['A6'] = False
        delete()
        return
    start = st[0]
    eid = start['event_id']
    alive = check_stream('A6', start)
    done = wait(lambda: ev_of(eid, 'capture_done') or ev_of(eid, 'person_not_found'), 120, step=0.5)
    wait(lambda: [e for e in ev_of(eid, 'assessment_updated') if e['severity'] == 'emergency'], 30, step=0.5)
    report_flow('A6', eid, m)
    pf = ev_of(eid, 'person_found')
    cd = ev_of(eid, 'capture_done')
    cl = caps(eid)
    if pf:
        say(f'A6 person_found evidence={pf[0]["evidence"]} target={pf[0]["target"]}')
    if cd:
        say(f'A6 capture_done detail={cd[0]["detail"]}')
    up = [e for e in ev_of(eid, 'assessment_updated') if e['severity'] == 'emergency']
    say(f'A6 격상(assessment_updated → emergency): {"있음" if up else "없음"}')
    arrived = ev_of(eid, 'arrived')
    if arrived:
        p = arrived[0]['pose']
        say(f'A6 arrived pose=({p["x"]}, {p["y"]}) 좌표까지 {math.hypot(p["x"] - 1.6, p["y"] + 0.45):.2f}m')
    RESULT['A6'] = bool(done and pf and pf[0]['evidence'] and cd and cl and arrived and up
                        and cd[0]['detail']['total'] == len(cl) and alive is not False)
    end_emergency('A6')
    delete()


def scene_an():
    say('=== AN: 경로 A + 사람 없음 (거실 빈 좌표 (-0.5, 0.5))')
    m, n0 = mark(), len(events())
    t0 = time.monotonic()
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': -0.5, 'y': 0.5}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        say('AN emergency_started 없음 NG')
        RESULT['AN'] = False
        return
    eid = st[0]['event_id']
    nf = wait(lambda: ev_of(eid, 'person_not_found'), 150, step=0.5)
    seq = report_flow('AN', eid, m)
    spin = [ln for ln in new_logs(m, pat=('360°',))]
    if nf:
        say(f'AN person_not_found detail={nf[0]["detail"]} ({time.monotonic() - t0:.0f}s)')
    RESULT['AN'] = bool(nf and spin and seq.count('arrived') + seq.count('nav_failed') >= 3
                        and 'person_found' not in seq)
    end_emergency('AN')
    cd = ev_of(eid, 'capture_done')
    say(f'AN 종료 후 capture_done detail={cd and cd[0]["detail"]}')


def scene_b6():
    say('=== B6: 경로 B 바닥 누움 (1.85, -0.45) → 신고 → 사진')
    spawn('lying_side', 1.85, -0.45, math.pi)
    m, n0 = mark(), len(events())
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 240, step=0.5)
    if not st:
        say('B6 emergency_started 없음 NG')
        RESULT['B6'] = False
        delete()
        return
    start = st[0]
    eid = start['event_id']
    alive = check_stream('B6', start)
    done = wait(lambda: ev_of(eid, 'capture_done'), 90, step=0.5)
    seq = report_flow('B6', eid, m)
    cd = ev_of(eid, 'capture_done')
    cl = caps(eid)
    if cd:
        say(f'B6 capture_done detail={cd[0]["detail"]}')
    first = cl[0]['since_started_sec'] if cl else None
    say(f'B6 첫 사진: 응급 시작 후 {first}s')
    RESULT['B6'] = bool(done and seq[:2] == ['emergency_started', 'person_found'] and cl
                        and cd[0]['detail']['total'] == len(cl) and alive is not False)
    end_emergency('B6')
    delete()


if __name__ == '__main__':
    scenes = sys.argv[1].split(',') if len(sys.argv) > 1 else ['B6', 'A6', 'AN']
    ok = wait(lambda: hb() and hb()['mode'] == 'patrol', 120, step=1.0)
    say(f'로봇 순찰 시작 {"OK" if ok else "NG"}')
    for sc in scenes:
        try:
            {'A6': scene_a6, 'AN': scene_an, 'B6': scene_b6}[sc]()
        except Exception as ex:  # noqa: BLE001
            say(f'{sc} 예외: {ex!r}')
            RESULT[sc] = False
        time.sleep(3)
    say(f'=== 결과 {RESULT}')
    with open(f'{S}/step6_result.txt', 'w', encoding='utf-8') as f:
        f.write('\n'.join(s5.OUT) + '\n')
    with open(f'{S}/step6_events.json', 'w', encoding='utf-8') as f:
        json.dump({'events': get('/mock/events'), 'captures': get('/mock/captures')}, f, ensure_ascii=False, indent=1)

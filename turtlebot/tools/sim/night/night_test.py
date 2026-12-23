"""시뮬 밤 시험 (12/13 설계 결정 3번). 비전 노드가 sim_dark_gain 으로 영상을 어둡게 받고, /tb3/light 가 켜지면 원래 밝기.

  N1 조명 있음: 마네킹 바닥 누움 + simulate_mmwave → 어두움 감지 → 조명 켬 → person_found
  N2 조명 없음: 같은 장면 → person_not_found detail.reason=too_dark (heartbeat person.detected=null, unavailable)
실행: night_run.sh (로봇을 장면마다 다른 설정으로 다시 띄움)
"""
import importlib.util
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('s5', os.path.join(HERE, '..', 'step5_sim_test.py'))
s5 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s5)
say, post, hb, events, wait, spawn, delete, end_emergency, log_lines = (
    s5.say, s5.post, s5.hb, s5.events, s5.wait, s5.spawn, s5.delete, s5.end_emergency, s5.log_lines)
PERSON = ('lying_side', 1.45, -0.35, 0.0)     # 침실 바닥 (침대 밖)
CMD = (1.55, -0.45)                           # mmWave 좌표 (약 0.14m 어긋남)
RESULT = {}


def bg(*args):
    subprocess.run(['bash', os.path.join(HERE, '..', 'bg.sh'), *args], capture_output=True, timeout=60)


def start_robot(overrides):
    bg('start', 'robot', 'ros2', 'launch', 'tb3_core', 'robot.launch.py',
       'extra_params:=' + os.path.join(HERE, overrides))
    old = (hb() or {}).get('boot_id')     # Mock 에 남은 이전 로봇의 heartbeat 와 구분
    return wait(lambda: hb() and hb()['boot_id'] != old and hb()['mode'] == 'patrol', 120, step=1.0)


def scene(tag, overrides, want_found):
    say(f'=== {tag}: {overrides}')
    ok = start_robot(overrides)
    say(f'{tag} 로봇 순찰 {"OK" if ok else "NG"}')
    h = wait(lambda: hb() and hb()['person'].get('observation_quality') and hb(), 10)
    say(f'{tag} 순찰 중 heartbeat person={h and h["person"]} modules.pose_detection='
        f'{h and h["modules"].get("pose_detection")}')
    n0 = len(events())
    spawn(*PERSON)
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': CMD[0], 'y': CMD[1]}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    eid = st and st[0]['event_id']
    res = wait(lambda: [e for e in events()[n0:] if e.get('event_id') == eid and
                        e['type'] in ('person_found', 'person_not_found')], 150, step=0.5)
    e = res[0] if res else {}
    lights = [ln.split(']')[-1].strip() for ln in log_lines() if '[조명]' in ln or '[촬영 LED]' in ln]
    say(f'{tag} 결과 {e.get("type", "timeout")} detail={e.get("detail")} evidence={e.get("evidence")}')
    say(f'{tag} 조명 로그 {lights[-4:]}')
    if want_found:
        RESULT[tag] = e.get('type') == 'person_found' and any('조명' in x and '켬' in x for x in
                                                               [ln for ln in log_lines() if '[조명]' in ln])
    else:
        RESULT[tag] = e.get('type') == 'person_not_found' and (e.get('detail') or {}).get('reason') == 'too_dark' \
            and not any('[조명] 켬' in ln for ln in log_lines())
    end_emergency(tag)
    time.sleep(2)
    off = [ln for ln in log_lines() if '[조명] 끔' in ln or '[촬영 LED] 끔' in ln]
    say(f'{tag} 종료 뒤 끔 로그 {len(off)}줄 → {"OK" if RESULT[tag] else "NG"}')
    delete()
    bg('stop', 'robot')
    time.sleep(2)


def main():
    only = sys.argv[1].split(',') if len(sys.argv) > 1 else ['N1', 'N2']
    for tag in only:
        scene(tag, 'night_light_on.yaml' if tag == 'N1' else 'night_light_off.yaml', want_found=(tag == 'N1'))
    say(f'=== 결과 {RESULT}')
    with open(os.path.join(s5.S, 'night_result.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(s5.OUT) + '\n')


if __name__ == '__main__':
    main()

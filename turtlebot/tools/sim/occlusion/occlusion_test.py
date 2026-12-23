"""가림 비교 실측 (12/13 설계 결정 1번, step/design_decisions.md) — Gazebo 드라이버.

질문: 방 구석 고정 카메라(천장 CCTV)와 '좌표를 받고 가서 보는 로봇'(경로 A) 중 누가 쓰러진 사람을 보나?
  - 고정 카메라: 거실 구석 (-0.85, -0.85), 높이 0.25m(축척 환산 약 2.5m), 아래로 0.4rad, 화각 92°
  - 가림막: 책장 (x -0.925~-0.45, y 0.35), 높이 0.16m(환산 1.6m)
  - 마네킹 자리 (축척 175mm)
      P1 트인 바닥, 카메라에 옆모습       (-0.45, -0.50)  대조군
      P2 책장 뒤, 몸이 x 방향             (-0.70,  0.65)  가림
      P3 책장 뒤, 몸이 y 방향             (-0.60,  0.65)  가림
      P4 트인 바닥, 머리가 카메라 쪽(단축) (-0.30, -0.65)
  - 자리마다: 고정 카메라 영상 6초(5fps 30장) 저장 → 나중에 occlusion_eval.py 가 같은 YOLO 로 인식률 계산
             로봇: simulate_mmwave(마네킹 좌표에서 (+0.15, −0.15) 어긋난 좌표 = mmWave 오차 흉내) → person_found 까지 시간
결과: $TB3_SIM_OUT/occlusion/{P1..P4}/*.jpg, occlusion_robot.json, occlusion_result.txt
"""
import importlib.util
import json
import math
import os
import subprocess
import sys
import threading
import time

import numpy as np
import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('s5', os.path.join(HERE, '..', 'step5_sim_test.py'))
s5 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s5)
say, post, hb, events, wait, spawn, delete, end_emergency = (
    s5.say, s5.post, s5.hb, s5.events, s5.wait, s5.spawn, s5.delete, s5.end_emergency)
OUT = os.path.join(s5.S, 'occlusion')

CAM = (-0.85, -0.85, 0.25, 0.4, math.radians(45))      # x, y, z, pitch(아래로 +), yaw
SHELF = (-0.6875, 0.35, 0.08)
PLACES = {
    'P1': ('lying_side', -0.45, -0.50, 0.0, '트인 바닥(대조군)'),
    'P2': ('lying_side', -0.70, 0.65, math.pi / 2, '책장 뒤(몸 x 방향)'),
    'P3': ('lying_side', -0.60, 0.65, 0.0, '책장 뒤(몸 y 방향)'),
    'P4': ('lying_side', -0.30, -0.65, math.radians(-70), '트인 바닥, 머리가 카메라 쪽'),
}
MMWAVE_ERR = (0.15, -0.15)


def spawn_sdf(name, path, x, y, z, R=0.0, P=0.0, Y=0.0):
    r = subprocess.run(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', name, '-file', path,
                        '-x', str(x), '-y', str(y), '-z', str(z), '-R', str(R), '-P', str(P), '-Y', str(Y)],
                       capture_output=True, text=True, timeout=60)
    ok = 'Successfully spawned' in r.stdout + r.stderr
    say(f'{name} 배치 ({x}, {y}, {z}) → {"OK" if ok else "실패 " + (r.stderr or r.stdout)[-200:]}')
    return ok


class Grabber:
    """고정 카메라 영상을 받아 두었다가 요청하면 일정 간격으로 저장."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('occlusion_grabber')
        self.latest = None
        self.node.create_subscription(Image, '/fixed_cam/cam/image_raw', self._on, qos_profile_sensor_data)
        self._th = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True)
        self._th.start()

    def _on(self, msg):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        self.latest = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()

    def save(self, d, n=30, period=0.2):
        os.makedirs(d, exist_ok=True)
        k = 0
        for i in range(n):
            if self.latest is not None:
                cv2.imwrite(os.path.join(d, f'{i:03d}.jpg'), self.latest, [cv2.IMWRITE_JPEG_QUALITY, 90])
                k += 1
            time.sleep(period)
        return k


def robot_trial(tag, x, y):
    n0 = len(events())
    tx, ty = round(x + MMWAVE_ERR[0], 3), round(y + MMWAVE_ERR[1], 3)
    t0 = time.monotonic()
    post('/mock/command', {'command': 'simulate_mmwave', 'parameters': {'x': tx, 'y': ty}, 'ttl': 30})
    st = wait(lambda: [e for e in events()[n0:] if e['type'] == 'emergency_started'], 10)
    if not st:
        return {'found': False, 'why': 'emergency_started 없음'}
    eid = st[0]['event_id']
    res = wait(lambda: [e for e in events()[n0:] if e['event_id'] == eid and
                        e['type'] in ('person_found', 'person_not_found')], 180, step=0.5)
    took = round(time.monotonic() - t0, 1)
    typ = res[0]['type'] if res else 'timeout'
    out = {'event_id': eid, 'command_xy': [tx, ty], 'result': typ, 'found': typ == 'person_found', 'sec': took}
    if res and typ == 'person_found':
        out['evidence'] = res[0].get('evidence')
        out['robot_pose'] = res[0].get('pose')
    # 사진 흐름이 끝날 때까지 조금 기다렸다가 종료 (사진 수도 기록)
    wait(lambda: [e for e in events()[n0:] if e['event_id'] == eid and e['type'] == 'capture_done'], 70, step=1.0)
    cd = [e for e in events()[n0:] if e['event_id'] == eid and e['type'] == 'capture_done']
    out['capture_done'] = cd[0].get('detail') if cd else None
    end_emergency(tag)
    wait(lambda: hb() and hb()['mode'] == 'patrol' and hb()['event_id'] is None, 20)
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    s5.OUT.clear()
    ok = wait(lambda: hb() and hb()['mode'] == 'patrol', 120, step=1.0)
    say(f'로봇 순찰 시작 {"OK" if ok else "NG"}')
    spawn_sdf('shelf', os.path.join(HERE, 'shelf.sdf'), *SHELF)
    cx, cy, cz, pitch, yaw = CAM
    spawn_sdf('fixed_cam', os.path.join(HERE, 'fixed_cam.sdf'), cx, cy, cz, P=pitch, Y=yaw)
    g = Grabber()
    got = wait(lambda: g.latest is not None, 20)
    say(f'고정 카메라 영상 {"수신 OK" if got else "없음 NG"}')
    os.makedirs(os.path.join(OUT, 'empty'), exist_ok=True)
    g.save(os.path.join(OUT, 'empty'), n=5)
    only = sys.argv[1].split(',') if len(sys.argv) > 1 else list(PLACES)
    robot = {}
    for tag in only:
        pose, x, y, yw, desc = PLACES[tag]
        say(f'=== {tag}: {desc} ({x}, {y})')
        spawn(pose, x, y, yw)
        time.sleep(2.0)
        n = g.save(os.path.join(OUT, tag))
        say(f'{tag} 고정 카메라 {n}장 저장')
        r = robot_trial(tag, x, y)
        robot[tag] = r
        say(f'{tag} 로봇 경로 A: {r.get("result")} {r.get("sec")}s evidence={r.get("evidence")} '
            f'capture_done={r.get("capture_done")}')
        delete()
        time.sleep(3)
    with open(os.path.join(OUT, 'occlusion_robot.json'), 'w', encoding='utf-8') as f:
        json.dump(robot, f, ensure_ascii=False, indent=1)
    say(f'=== 로봇 결과 { {k: (v.get("result"), v.get("sec")) for k, v in robot.items()} }')
    with open(os.path.join(OUT, 'occlusion_result.txt'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(s5.OUT) + '\n')
    rclpy.shutdown()                 # spin 스레드가 먼저 끝나야 함 (노드부터 지우면 종료 때 abort)
    g._th.join(timeout=5)
    g.node.destroy_node()


if __name__ == '__main__':
    main()

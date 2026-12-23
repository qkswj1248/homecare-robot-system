"""YOLO 단독 vs YOLO+VLM 비교 실험용 장면 촬영 (Gazebo, 정답 포함). tools/vlm/compare/README.md

    (시뮬: ros2 launch tb3_home sim_home.launch.py gui:=false)
    python3 tools/vlm/compare/capture.py <출력 폴더> [장면 이름 일부: 그 장면만 다시 찍기]
- 로봇 모델은 화면에 안 걸리게 지우고, 로봇 카메라와 같은 사양의 가상 카메라(vcam.sdf)를 높이 0.107m 에 둔다.
- 침대 위는 넣지 않음: 카메라(0.107m)가 침대 윗면(0.15m)보다 낮아 원리상 안 보인다(지도 구역이 거른다).
- 사람(마네킹)은 거실 (-0.45, 0.0) 에 두고, 카메라를 +x 쪽에 거리 d 만큼 떨어뜨려 -x 를 보게 한다.
- 몸 방향 θ = 머리 방향과 '카메라 쪽' 사이 각도 (0 = 머리가 카메라 쪽, 90 = 옆모습, 180 = 발이 카메라 쪽).
결과: <출력>/*.jpg + labels.json (파일 → 정답·조건)
"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image

HERE = Path(__file__).resolve().parent
OCCLUDER = HERE / 'occluder.sdf'   # 책장 크기 상자. tools/sim/occlusion/shelf.sdf 는 카메라 영상에 안 그려짐(재질)
CAM_Z = 0.107
PX, PY = -0.45, 0.0                 # 사람 위치 (거실 가운데 왼쪽, 뒤 벽 x=-1.0 까지 0.55m)


def sh(args, timeout=60):
    return subprocess.run(args, capture_output=True, text=True, timeout=timeout)


def delete(name):
    sh(['ros2', 'service', 'call', '/delete_entity', 'gazebo_msgs/srv/DeleteEntity', f'{{name: {name}}}'], 20)


def spawn_file(name, path, x, y, z, yaw):
    p = sh(['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', name, '-file', str(path),
            '-x', f'{x:.4f}', '-y', f'{y:.4f}', '-z', f'{z:.4f}', '-Y', f'{yaw:.4f}'])
    if 'Successfully' not in p.stdout + p.stderr:
        raise RuntimeError(f'spawn {name}: {(p.stdout + p.stderr)[-300:]}')


def spawn_figure(pose, x, y, yaw, z=0.0, name='figure'):
    p = sh(['ros2', 'launch', 'tb3_home', 'spawn_figure.launch.py', f'pose:={pose}', f'x:={x:.4f}', f'y:={y:.4f}',
            f'yaw:={yaw:.4f}', f'z:={z:.4f}', f'name:={name}'], 90)
    if 'Successfully' not in p.stdout + p.stderr:
        raise RuntimeError(f'spawn {name}: {(p.stdout + p.stderr)[-300:]}')


def scenes():
    """(파일 이름, 정답, 조건 dict, 사람 설정, 카메라 (x, y, yaw), 가림 (x, y, yaw) 또는 None)"""
    out = []
    # 1) 바닥 누움: 자세 3 × 몸 방향 5 × 거리 3, 가림 없음
    for pose in ('lying_side', 'lying_back', 'lying_front'):
        for th in (0, 45, 90, 135, 180):
            for d in (0.4, 0.7, 1.0):
                out.append(dict(pose=pose, theta=th, d=d, occl='none', gt='fallen'))
    # 2) 부분 가림: 책장이 몸 절반(머리 쪽 또는 발 쪽)을 가림. 옆모습·비스듬 × 거리 2
    for pose in ('lying_side', 'lying_back', 'lying_front'):
        for th in (90, 45):
            for d in (0.5, 0.8):
                for half in ('head', 'feet'):
                    out.append(dict(pose=pose, theta=th, d=d, occl=f'half_{half}', gt='fallen'))
    # 3) 완전 가림: 책장 바로 뒤
    for pose in ('lying_side', 'lying_back'):
        for d in (0.5, 0.8):
            out.append(dict(pose=pose, theta=90, d=d, occl='full', gt='fallen'))
    # 4) 음성: 서 있음 (얼굴 방향 4 × 거리 3)
    for th in (0, 90, 180, 270):
        for d in (0.4, 0.7, 1.0):
            out.append(dict(pose='standing', theta=th, d=d, occl='none', gt='not_fallen'))
    # 5) 음성: 사람 없음 (같은 카메라 자리 3곳 + 책장만 있는 장면 2곳)
    for d in (0.4, 0.7, 1.0):
        out.append(dict(pose=None, theta=0, d=d, occl='none', gt='not_fallen'))
    for d in (0.5, 0.8):
        out.append(dict(pose=None, theta=0, d=d, occl='full', gt='not_fallen'))
    for s in out:
        s['name'] = '_'.join(str(v) for v in (s['gt'], s['pose'] or 'empty', f"th{s['theta']}", f"d{s['d']}",
                                              s['occl']))
    return out


def geometry(s):
    """사람 (x, y, yaw), 카메라 (x, y, yaw), 가림 (x, y, yaw) 또는 None."""
    cx, cy, cyaw = PX + s['d'], PY, math.pi            # 카메라는 사람의 +x 쪽에서 -x 를 봄
    head = math.radians(s['theta'])                     # 카메라 쪽(+x)에서 θ 만큼 돌린 머리 방향
    fig = (PX, PY, head, 0.0)
    oc = None
    if s['occl'] == 'full':
        oc = (PX + 0.12, PY, math.pi / 2)               # 사람과 카메라 사이, 시선에 수직
    elif s['occl'].startswith('half_'):
        # 머리(또는 발) 끝 쪽만 가리게: 책장(길이 0.475) 끝을 몸 중심 선에 맞춤
        hx, hy = math.cos(head), math.sin(head)         # 머리 방향 단위 벡터
        sign = 1.0 if s['occl'] == 'half_head' else -1.0
        side = sign * (1 if hy >= 0 else -1)            # 머리 쪽이 화면 어느 옆(y)인지
        oc = (PX + 0.12, PY + side * 0.2375, math.pi / 2)
    return fig, (cx, cy, cyaw), oc


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 if hasattr(msg, 'header') else \
        msg.clock.sec + msg.clock.nanosec * 1e-9


def grab(node, box, settle=0.5):
    """장면을 바꾼 뒤 시뮬 시각으로 settle 초 이후에 찍힌 프레임만 받는다.
    받은 시각으로 거르면 DDS 대기열에 남은 이전 장면 프레임이 섞인다(실측: 2~3장 밀림)."""
    t0 = time.time()
    while box.get('clock') is None and time.time() - t0 < 10:   # 장면을 다 놓은 뒤의 시뮬 시각
        rclpy.spin_once(node, timeout_sec=0.1)
    after = box['clock'] + settle
    while time.time() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.1)
        msg = box.get('m')
        if msg is not None and stamp(msg) >= after:
            a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            a = a.reshape(msg.height, msg.width, 3)
            return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
    raise RuntimeError('vcam 새 프레임 없음')


def main():
    out = Path(sys.argv[1]).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('vlm_compare_capture')
    box = {}
    node.create_subscription(Image, '/vcam/cam/image_raw', lambda m: box.__setitem__('m', m), qos_profile_sensor_data)
    node.create_subscription(Clock, '/clock', lambda m: box.__setitem__('clock', stamp(m)), qos_profile_sensor_data)
    delete(os.environ.get('TURTLEBOT3_MODEL', 'waffle'))   # 로봇 모델이 화면에 안 걸리게
    only = sys.argv[2] if len(sys.argv) > 2 else ''     # 이름에 이 글자가 든 장면만 다시 찍기 (예: _half)
    lp = out / 'labels.json'
    labels = json.loads(lp.read_text()) if only and lp.exists() else {}
    todo = [s for s in scenes() if only in s['name']]
    prev, alive = None, []
    for i, s in enumerate(todo):
        fig, cam, oc = geometry(s)
        for n in alive:
            delete(n)
        # 모델 이름은 장면마다 다르게: 같은 이름을 지우자마자 다시 만들면 Gazebo 가 새 모델까지 지우거나
        # 화면에 옛 모델이 남았다(실측: 다른 장면 두 장이 바이트까지 같음)
        alive = [f'vcam_{i}']
        if s['pose']:
            alive.append(f'figure_{i}')
            spawn_figure(s['pose'], fig[0], fig[1], fig[2], fig[3], f'figure_{i}')
        if oc:
            alive.append(f'occluder_{i}')
            spawn_file(f'occluder_{i}', OCCLUDER, oc[0], oc[1], 0.08, oc[2])
        spawn_file(f'vcam_{i}', HERE / 'vcam.sdf', cam[0], cam[1], CAM_Z, cam[2])
        # 화면 갱신이 시뮬 시각보다 늦을 수 있어, 직전 장면과 거의 같으면 더 기다렸다 다시 찍는다
        for k in range(4):
            box['clock'] = None
            img = grab(node, box, settle=1.5 + 1.5 * k)
            if prev is None or np.abs(img.astype(int) - prev).mean() > 0.3:
                break
            print(f'  직전 장면과 같음 → 다시 ({k + 1})', flush=True)
        prev = img.astype(int)
        fn = s['name'] + '.jpg'
        cv2.imwrite(str(out / fn), img)
        labels[fn] = {k: v for k, v in s.items() if k != 'name'}
        print(f'[{i + 1}/{len(todo)}] {fn}', flush=True)
    for n in alive:
        delete(n)
    (out / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=1))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

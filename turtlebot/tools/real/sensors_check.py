"""부착 센서·장치 연동 확인 (sensors.sh 가 부름). Pi 에서 bringup·카메라·tb3_pi(pi_io.launch.py) 가 떠 있어야 한다.

단계: speaker → led → lidar → camera → measure. 각 단계 OK/FAIL, 마지막에 요약.
    python3 sensors_check.py [--only camera,measure] [--cam /camera/image_raw/compressed] [--yes]
--yes 는 사람에게 묻는 확인(들렸나? 켜졌나?)을 건너뛴다.
"""
import argparse
import math
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import Bool, String

from tb3_core.aruco import ArucoConfig, ArucoHomeDetector

MEASURE = os.path.expanduser('~/tb3_demo/real_measure.yaml')
ROBOT_YAML = os.path.join(os.path.dirname(__file__), '../../ros2_ws/src/tb3_core/config/robot.yaml')
OUT = os.path.expanduser(os.environ.get('TB3_REAL_OUT', '~/tb3_real_out'))
results = []


def out(level, name, msg):
    results.append((level, name, msg))
    c = {'OK': '\033[32m', 'WARN': '\033[33m', 'FAIL': '\033[31m'}[level]
    print(f'{c}{level:<4}\033[0m  {name:<10} {msg}', flush=True)


def ask(a, q):
    if a.yes:
        return True
    return input(f'  ? {q} [y/n] ').strip().lower().startswith('y')


def spin_for(node, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def cam_params():
    """robot.yaml → real_overrides.yaml → real_measure.yaml(있으면) 순서로 덮은 카메라 장착 값."""
    p = yaml.safe_load(open(ROBOT_YAML))['tb3_robot']['ros__parameters']
    v = {k: p[k] for k in ('camera_height', 'camera_x', 'camera_y', 'camera_hfov', 'dock_aruco_id', 'dock_aruco_size',
                         'camera_yaw', 'camera_pitch')}
    for f in (os.path.join(os.path.dirname(__file__), 'real_overrides.yaml'), MEASURE):
        if os.path.exists(f):
            q = (yaml.safe_load(open(f)) or {}).get('tb3_robot', {}).get('ros__parameters', {})
            v.update({k: x for k, x in q.items() if k in v})
    return v


def step_speaker(node, a):
    pub = node.create_publisher(String, '/tb3/speech', 10)
    spin_for(node, 1.0)
    if pub.get_subscription_count() == 0:
        return out('FAIL', 'speaker', '/tb3/speech 구독자 없음 → Pi 에서 ros2 launch tb3_pi pi_io.launch.py')
    for clip in ('dispatch_notice', 'med_reminder'):
        pub.publish(String(data=clip))
        spin_for(node, 3.5)
    if ask(a, '로봇 스피커에서 "확인하러 갑니다", "약 드실 시간입니다" 두 문장이 들렸나요?'):
        out('OK', 'speaker', '재생 확인')
    else:
        out('FAIL', 'speaker', '안 들림 → Pi 에서 aplay -l 로 장치 확인 후 pi_io.yaml audio_device (예: plughw:1,0), 볼륨 alsamixer')


def step_led(node, a):
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(Bool, '/tb3/rec_led', qos)
    spin_for(node, 1.0)
    if pub.get_subscription_count() == 0:
        return out('FAIL', 'led', '/tb3/rec_led 구독자 없음 → Pi 에서 pi_io.launch.py')
    pub.publish(Bool(data=True))
    spin_for(node, 1.0)
    ok = ask(a, '녹화 LED(빨강)가 켜졌나요?')
    pub.publish(Bool(data=False))
    spin_for(node, 1.0)
    ok = ok and ask(a, '이제 꺼졌나요?')
    out('OK' if ok else 'FAIL', 'led', '켜기·끄기 확인' if ok else
        'GPIO18(핀12)→330Ω→LED(+), LED(-)→GND(핀14) 배선과 LED 방향, pi_io.yaml led_active_high 확인')


def sector(scan, deg, half=10):
    """scan 에서 deg 방향 ±half 도 안의 최소 거리 (로봇 기준 0=정면, +90=왼쪽)."""
    vals = []
    for i, r in enumerate(scan.ranges):
        ang = math.degrees(scan.angle_min + i * scan.angle_increment)
        d = (ang - deg + 180) % 360 - 180
        if abs(d) <= half and scan.range_min < r < scan.range_max and math.isfinite(r):
            vals.append(r)
    return min(vals) if vals else float('nan')


def step_lidar(node, a):
    box = {}
    node.create_subscription(LaserScan, '/scan', lambda m: box.__setitem__('s', m), qos_profile_sensor_data)
    spin_for(node, 2.0)
    if 's' not in box:
        return out('FAIL', 'lidar', '/scan 없음')
    print('  손이나 상자를 로봇 정면 약 20cm 에 두세요. 5초 동안 방향별 거리(m)를 보여 줍니다.')
    t0 = time.time()
    hit = False
    while time.time() - t0 < 5.0:
        spin_for(node, 0.5)
        s = box['s']
        f, l, r, b = (sector(s, d) for d in (0, 90, -90, 180))
        print(f'    정면 {f:5.2f}  왼쪽 {l:5.2f}  오른쪽 {r:5.2f}  뒤 {b:5.2f}', flush=True)
        hit = hit or (0.1 < f < 0.35)
    if hit and ask(a, '정면 값이 0.2 근처로 줄었나요?'):
        out('OK', 'lidar', '정면 방향 일치 (HOME 정차 dock_stop_dist 가 정면 라이다를 씀)')
    else:
        out('FAIL', 'lidar', '정면 값이 안 바뀜 → 라이다 장착 방향/base_scan TF yaw 가 돌아가 있음. HOME 정차가 틀어짐')


def step_camera(node, a):
    box = {}
    typ = CompressedImage if a.cam.endswith('compressed') else Image
    node.create_subscription(typ, a.cam, lambda m: box.setdefault('m', m), qos_profile_sensor_data)
    spin_for(node, 3.0)
    if 'm' not in box:
        return out('FAIL', 'camera', f'{a.cam} 프레임 없음')
    m = box['m']
    if typ is CompressedImage:
        img = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
    else:
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        if m.encoding == 'rgb8':
            img = img[:, :, ::-1]
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, time.strftime('camera_%m%d_%H%M%S.jpg'))
    cv2.imwrite(path, img)
    h, w = img.shape[:2]
    bright = float(img.mean())
    out('OK' if 20 < bright < 235 else 'WARN', 'camera', f'{w}x{h}, 평균 밝기 {bright:.0f}, 저장 {path}')
    print('  사진을 열어 위아래·좌우가 맞는지 보세요 (거꾸로면 카메라 노드 회전/flip 설정).')
    v = cam_params()
    det = ArucoHomeDetector(ArucoConfig(marker_id=int(v['dock_aruco_id']), marker_size=float(v['dock_aruco_size']),
                                        cam_x=float(v['camera_x']), cam_y=float(v['camera_y']),
                                        hfov=float(v['camera_hfov']), cam_yaw=float(v['camera_yaw']),
                                        cam_pitch=float(v['camera_pitch'])))
    obs = det.detect(img)
    if obs is None:
        out('WARN', 'aruco', f'HOME 마커(ID {v["dock_aruco_id"]}) 안 보임. 마커 앞 0.5m 에 로봇을 두고 다시: --only camera')
    else:
        out('OK', 'aruco', f'마커까지 전방 {obs.forward_m:.3f}m, 좌측 {obs.left_m:+.3f}m. '
            '줄자로 잰 base_footprint(바퀴축 중심)→마커 거리와 3cm 넘게 다르면 camera_x·camera_hfov 를 고친다')


def step_measure(node, a):
    v = cam_params()
    print('  카메라 장착 위치 실측 (base_footprint = 두 바퀴 축 중심의 바닥점 기준, m). 엔터 = 현재 값 유지')
    new = {}
    for k, desc in (('camera_height', '바닥→렌즈 중심 높이'), ('camera_x', '바퀴축→렌즈 전방 거리'),
                    ('camera_y', '중심선→렌즈 좌측 거리(오른쪽이면 음수)'), ('camera_hfov', '수평 화각 rad')):
        if a.yes:
            new[k] = float(v[k])
            continue
        s = input(f'    {k} ({desc}) [{v[k]}]: ').strip()
        new[k] = float(s) if s else float(v[k])
    os.makedirs(os.path.dirname(MEASURE), exist_ok=True)
    with open(MEASURE, 'w') as f:
        f.write('# 실물 카메라 장착 실측값 (tools/real/sensors.sh 가 씀). up.sh 가 robot.yaml 위에 덮어씀\n')
        yaml.safe_dump({'tb3_robot': {'ros__parameters': new}}, f, sort_keys=False)
    out('OK', 'measure', f'{MEASURE} 저장: ' + ', '.join(f'{k}={x}' for k, x in new.items()))


STEPS = {'speaker': step_speaker, 'led': step_led, 'lidar': step_lidar, 'camera': step_camera, 'measure': step_measure}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', default=','.join(STEPS))
    ap.add_argument('--cam', default='/camera/image_raw/compressed')
    ap.add_argument('--yes', action='store_true')
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('tb3_sensors_check')
    for name in a.only.split(','):
        print(f'\n== {name}')
        STEPS[name.strip()](node, a)
    node.destroy_node()
    rclpy.shutdown()
    print('\n== 요약')
    for lvl, name, _ in results:
        print(f'  {lvl:<4} {name}')
    return sum(1 for r in results if r[0] == 'FAIL')


if __name__ == '__main__':
    raise SystemExit(main())

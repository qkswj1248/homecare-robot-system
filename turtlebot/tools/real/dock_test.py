#!/usr/bin/env python3
"""HOME 도킹만 따로 시험. 로봇 노드와 같은 코드(tb3_core/dock.py, aruco.py)와 같은 조향식을 **Pi 안에서** 돌린다 (Wi-Fi 가 끊겨도 멈춤).

노트북: bash tools/real/dock_test.sh          # 점검만 (움직이지 않음)
        bash tools/real/dock_test.sh --go     # 마커 앞 0.45~0.9m 에서 진입 → 정차
        bash tools/real/dock_test.sh --undock --go    # 직선 후진으로 나오기
멈춤: 센서·영상 끊김, 옆·뒤 장애물, 시간 초과, Ctrl+C, 파일 /tmp/dock_stop. 지도 폴백은 없음(마커가 안 보이면 출발 안 함).
"""
import argparse, json, math, os, signal, sys, time
from dataclasses import fields
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan
from dock_aruco import ArucoConfig, ArucoHomeDetector
from dock_core import (DockConfig, DockController, align_w, front_min, front_wall_angle, marker_lateral_offset, sector_min,
                       steer_w, wrap)

STOP = '/tmp/dock_stop'
P = dict(dock_align_gain=1.5, dock_align_max_w=0.4, dock_align_min_w=0.15)
P.update(json.load(open(f'{HERE}/dock_params.json')))


class Abort(Exception):
    pass


class T:
    def __init__(s, a):
        s.a, s.n = a, rclpy.create_node('dock_test')
        s.scan = s.odom = s.obs = s.jpg = None
        s.ts = s.to = s.ta = s.ti = 0.0
        s.volt, s.pub, s.lat, s.seen, s.log = None, None, None, 0, []
        s.det = ArucoHomeDetector(ArucoConfig(marker_id=P['dock_aruco_id'], marker_size=P['dock_aruco_size'], cam_x=P['camera_x'],
                                              cam_y=P['camera_y'], hfov=P['camera_hfov'], cam_yaw=P['camera_yaw'], cam_pitch=P['camera_pitch']))
        names = {f.name for f in fields(DockConfig)}
        s.dock = DockController(DockConfig(**{k[5:]: v for k, v in P.items() if k.startswith('dock_') and k[5:] in names} |
                                           {k: v for k, v in P.items() if k in names}))
        s.n.create_subscription(LaserScan, '/scan', s.on_scan, Q)
        s.n.create_subscription(Odometry, '/odom', s.on_odom, Q)
        s.n.create_subscription(BatteryState, '/battery_state', lambda m: setattr(s, 'volt', m.voltage), Q)
        s.n.create_subscription(CompressedImage, '/camera/image_raw/compressed', s.on_img, Q)

    def on_scan(s, m): s.scan, s.ts = m, time.monotonic()

    def on_odom(s, m):
        q = m.pose.pose.orientation
        s.to = time.monotonic()
        s.odom = (m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x)

    def on_img(s, m):
        s.jpg, s.ti = bytes(m.data), time.monotonic()
        o = s.det.detect(cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE))
        if o is not None:
            s.obs, s.ta = o, time.monotonic()
            s.seen += 1

    def spin(s, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(s.n, timeout_sec=0.02)

    def ar(s): return s.obs if time.monotonic() - s.ta <= P['dock_aruco_stale_sec'] else None

    def front(s): return front_min(s.scan.ranges, s.scan.angle_min, s.scan.angle_increment, s.dock.cfg.front_sector_deg)

    def wall(s): return front_wall_angle(s.scan.ranges, s.scan.angle_min, s.scan.angle_increment, sector_deg=P['dock_wall_sector_deg'],
                                         min_range=max(0.08, float(s.scan.range_min)))

    def sec(s, a, b): return sector_min(s.scan.ranges, s.scan.angle_min, s.scan.angle_increment, a, b, 0.13)

    def rear(s):
        v = []
        for i, r in enumerate(s.scan.ranges):
            t = s.scan.angle_min + i * s.scan.angle_increment
            if math.isfinite(r) and r > 0.13 and r * math.cos(t) < 0 and abs(r * math.sin(t)) < 0.18:
                v.append(-r * math.cos(t))
        v.sort()
        return v[1] if len(v) > 1 else 9.0

    def send(s, v, w):
        if s.pub:
            t = Twist(); t.linear.x, t.angular.z = float(v), float(w); s.pub.publish(t)

    def stop(s):
        for _ in range(6):
            s.send(0, 0); time.sleep(0.02)

    def guard(s, v):
        now = time.monotonic()
        if os.path.exists(STOP): raise Abort(f'{STOP} 있음')
        if now - s.to > 0.4 or now - s.ts > 0.6: raise Abort('센서 끊김')
        side = min(x for x in (s.sec(60, 120), s.sec(-120, -60), 9.0) if x is not None)
        if side < 0.17: raise Abort(f'옆 장애물 {side:.2f}m')
        if v < 0 and s.rear() < 0.30: raise Abort(f'뒤 장애물 {s.rear():.2f}m')

    def report(s, tag):
        f, w, o = s.front(), s.wall(), s.ar()
        print(f'{tag}: 정면 {f:.3f}m, 벽 각도 {"없음" if w is None else f"{math.degrees(w):+.1f}도"}, 왼쪽 {s.sec(60, 120)}, 오른쪽 {s.sec(-120, -60)}, 뒤 {s.rear():.2f}m, 마커 '
              + ('안 보임' if o is None else f'앞 {o.forward_m:.3f}m 왼쪽 {100 * o.left_m:+.1f}cm 방향 {math.degrees(o.bearing_rad):+.1f}도'), flush=True)

    def run(s):
        a = s.a
        s.spin(4.0)
        if s.scan is None or s.odom is None: raise Abort('/scan 또는 /odom 이 안 들어옴')
        n = s.n.count_publishers('/cmd_vel')
        print(f'영상에서 마커 {s.seen}번 읽음, 배터리 {s.volt or 0:.2f}V, 다른 cmd_vel 발행자 {n}개, 벽 앞 정지 거리 {s.dock.cfg.stop_dist}m')
        s.report('지금')
        if s.jpg: open(f'{HERE}/dock_before.jpg', 'wb').write(s.jpg)
        bad = []
        if n: bad.append('운전 창 등 다른 노드가 cmd_vel 을 내고 있음')
        if not a.undock:
            if s.ar() is None: bad.append('마커가 안 보임')
            elif abs(s.obs.bearing_rad) > P['dock_align_max_err']: bad.append('마커가 너무 옆에 있음')
            if not 0.42 <= s.front() <= 0.95: bad.append(f'정면 {s.front():.2f}m (라이다 기준 0.42~0.95m 필요)')
        elif s.rear() < P['dock_undock_dist'] + 0.30: bad.append('뒤 공간 부족')
        if bad: raise Abort(' / '.join(bad))
        if not a.go:
            print('점검 통과. 움직이려면 --go'); return
        s.pub = s.n.create_publisher(Twist, '/cmd_vel', 10); s.spin(0.8)
        if a.undock:
            yaw = s.odom[2]; s.dock.start_undock(time.monotonic())
        else:
            t0 = time.monotonic()
            while True:                                           # 정렬: robot_node align 과 같음
                s.spin(0.05); s.guard(0); o = s.ar()
                if time.monotonic() - t0 > P['dock_align_timeout']: raise Abort('방향 맞춤 시간 초과')
                if o is None: s.send(0, 0); continue
                if abs(o.bearing_rad) <= P['dock_align_tol']: break
                s.send(0, align_w(o.bearing_rad, P['dock_align_gain'], P['dock_align_max_w'], P['dock_align_min_w']))
            s.stop(); s.spin(0.4); w = s.wall(); s.report('정렬 끝')
            yaw = wrap(s.odom[2] + (w if w is not None else s.obs.normal_yaw_rad)); s.dock.start_dock(time.monotonic())
        tp = 0.0
        while not s.dock.done:                                    # 진입·이탈: robot_node _dock_steer 와 같음
            s.spin(0.05); now = time.monotonic()
            v, w = s.dock.step(now, s.front(), s.odom[3], s.odom[:2]); s.guard(v); lat = 0.0
            if v > 0:
                e = s.wall()
                if e is not None and abs(wrap(s.odom[2] + e - yaw)) < 0.45: yaw = wrap(s.odom[2] + e)
                o = s.ar()
                if o is not None and o.forward_m >= P['dock_aruco_min_dist']:
                    lat = marker_lateral_offset(o.forward_m, o.left_m, wrap(yaw - s.odom[2])); s.lat = lat
            if v:
                w = steer_w(lat, wrap(yaw - s.odom[2]), P['dock_line_gain'], P['dock_line_max_turn'], P['dock_heading_gain'], P['dock_heading_max_w'])
            s.send(v, w); s.log.append([round(now, 3), s.front(), v, round(w, 3), round(lat, 4), *[round(x, 4) for x in s.odom]])
            if now - tp > 1.5:
                tp = now; print(f'  {s.dock.state} 정면 {s.front():.3f}m 옆 {100 * lat:+.1f}cm w {w:+.2f} 마커 {"O" if s.ar() else "X"}', flush=True)
        s.stop(); s.spin(0.8)
        print(f'결과: {s.dock.state}' + (f' ({s.dock.reason})' if s.dock.reason else '') + ('' if s.lat is None else f', 마지막으로 잰 옆 오차 {100 * s.lat:+.1f}cm'))
        s.report('멈춘 자리')
        if s.jpg: open(f'{HERE}/dock_after.jpg', 'wb').write(s.jpg)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--go', action='store_true'); ap.add_argument('--undock', action='store_true')
    a = ap.parse_args()

    def sig(*_): raise Abort('중지 신호')
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    for x in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(x, sig)
    t, rc = T(a), 0
    try:
        t.run()
    except Abort as e:
        print(f'중단: {e}', flush=True); rc = 1
    finally:
        t.stop(); json.dump(t.log, open(f'{HERE}/dock_log.json', 'w'))
    return rc


if __name__ == '__main__':
    raise SystemExit(main())

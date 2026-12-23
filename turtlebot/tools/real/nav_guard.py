#!/usr/bin/env python3
"""Pi 안에서 도는 자율주행 안전 중계기: /cmd_vel_laptop(노트북 NAV2) → 검사 → /cmd_vel.

turtlebot3_node 는 속도 명령이 끊겨도 마지막 속도를 유지한다 → Wi-Fi 가 막히면 여기서 멈춘다.
멈춤 조건: 명령 0.4초 끊김 / 노트북 신호(/nav_beat) 0.6초 넘게 늦음 / 라이다 끊김 / 진행 방향 가까운 장애물 / /tmp/nav_stop
속도 상한: 직진 0.10, 후진 0.05 m/s, 회전 0.6 rad/s
"""
import math, os, signal, sys, time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

VF, VB, W, STOP = 0.10, 0.05, 0.6, '/tmp/nav_stop'
FRONT, REAR, HALF, GAP = 0.069, 0.197, 0.16, 0.08      # base_footprint 에서 앞·뒤 끝, 반폭, 멈출 여유 (m)


class Quit(Exception):
    pass


def main():
    def sig(*_): raise Quit('중지 신호')
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    for x in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(x, sig)
    n = rclpy.create_node('nav_guard'); s = dict(cmd=None, tc=0.0, scan=None, ts=0.0, lag=9.9, tb=0.0)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    now = time.monotonic
    n.create_subscription(Twist, '/cmd_vel_laptop', lambda m: s.update(cmd=m, tc=now()), 1)
    n.create_subscription(LaserScan, '/scan', lambda m: s.update(scan=m, ts=now()), Q)
    n.create_subscription(Header, '/nav_beat', lambda m: s.update(lag=time.time() - m.stamp.sec - m.stamp.nanosec * 1e-9, tb=now()), 1)
    end, was, said, moving = now() + float(sys.argv[1] if len(sys.argv) > 1 else 300), None, 0.0, False
    print('안전 중계 시작', flush=True)
    try:
        while now() < end:
            t = now() + 0.05
            while now() < t: rclpy.spin_once(n, timeout_sec=0.01)
            if os.path.exists(STOP): raise Quit('정지 파일')
            c, why, v, w = s['cmd'], None, 0.0, 0.0
            if c is not None and now() - s['tc'] < 0.4:
                v, w = max(-VB, min(VF, c.linear.x)), max(-W, min(W, c.angular.z))
            elif moving: why = '명령 끊김'
            if (v or w) and (now() - s['tb'] > 0.6 or s['lag'] > 0.6): why = f'Wi-Fi 지연 {max(s["lag"], now() - s["tb"]):.1f}초'
            if (v or w) and now() - s['ts'] > 0.5: why = '라이다 끊김'
            if why: v = w = 0.0
            elif v:
                m, near = s['scan'], 0
                for i, r in enumerate(m.ranges):
                    if not (0.13 < r < 1.0): continue
                    a = m.angle_min + i * m.angle_increment; x, y = r * math.cos(a) - 0.064, r * math.sin(a)
                    if abs(y) < HALF and ((v > 0 and 0 < x < FRONT + GAP) or (v < 0 and -REAR - GAP < x < 0)): near += 1
                if near >= 3: why, v = '진행 방향 장애물', 0.0
            if v or w or moving:
                o = Twist(); o.linear.x, o.angular.z = float(v), float(w); pub.publish(o)
            moving = bool(v or w)
            if why and (why.split()[0] != (was or '').split(' ')[0] or now() - said > 2): said = now(); print(f'멈춤: {why}', flush=True)
            was = why
    except Quit as e:
        print(f'끝: {e}', flush=True)
    finally:
        for _ in range(8): pub.publish(Twist()); time.sleep(0.02)


if __name__ == '__main__':
    main()

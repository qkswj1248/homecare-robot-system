"""카메라 자동 보정 1/2: 마커 앞에서 조금 움직이고 멈춰서 찍기. **Pi 안에서** 돌린다 (Wi-Fi 가 끊겨도 멈출 수 있게).

    python3 calib_collect.py --out DIR          # 점검만 (움직이지 않음, cmd_vel 발행자도 안 만듦)
    python3 calib_collect.py --out DIR --go     # 실제 이동

동작: 시작 자리에서 뒤로 최대 --back m 물러나며 지점마다 제자리 좌우 회전(최대 18도)하고 멈춰서 촬영.
돌아오는 길에 중간 지점에서 검증용(hold=1)을 찍는다. 시작 자리보다 벽에 가까이 가지 않는다.
멈춤: 앞·뒤·둘레 장애물, 센서 끊김, 이동 범위 이탈, 시간 초과, Ctrl+C, 파일 /tmp/calib_stop 생성.
"""
import argparse
import json
import math
import os
import signal
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CompressedImage, LaserScan

BODY = 0.13          # 이보다 가까운 라이다 점은 로봇 기둥 (실측 0.08~0.11m)
CAM_FROM_LIDAR = 0.133
STOP_FILE = '/tmp/calib_stop'


class Abort(Exception):
    pass


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def sector_min(scan, deg, half):
    """deg 방향 ±half 도 안의 가까운 거리. 잡음 한 점에 안 속게 두 번째로 가까운 값."""
    v = []
    for i, r in enumerate(scan.ranges):
        a = math.degrees(wrap(scan.angle_min + i * scan.angle_increment - math.radians(deg)))
        if abs(a) <= half and math.isfinite(r) and r > BODY:
            v.append(r)
    v.sort()
    return v[1] if len(v) > 1 else float('inf')


def rear_gap(scan):
    """뒤로 지나갈 길(로봇 폭 좌우 0.153m + 여유 = ±0.25m) 안에서 가장 가까운 물체까지 거리."""
    v = []
    for i, r in enumerate(scan.ranges):
        if math.isfinite(r) and r > BODY:
            a = scan.angle_min + i * scan.angle_increment
            if r * math.cos(a) < 0 and abs(r * math.sin(a)) < 0.25:
                v.append(-r * math.cos(a) if abs(r * math.sin(a)) > 0.16 else r)
    v = sorted(x for x in v if x > 0.0)
    return v[1] if len(v) > 1 else float('inf')


class Collector:
    def __init__(self, a):
        self.a = a
        self.n = rclpy.create_node('calib_collect')
        self.odom = self.scan = None
        self.t_odom = self.t_scan = 0.0
        self.imgs, self.scans, self.odoms = [], [], []
        self.rec = False
        self.n.create_subscription(Odometry, '/odom', self.on_odom, Q)
        self.n.create_subscription(LaserScan, '/scan', self.on_scan, Q)
        self.n.create_subscription(CompressedImage, '/camera/image_raw/compressed', self.on_img, Q)
        self.pub = None
        self.stamped = False
        self.x0 = self.y0 = self.yaw0 = self.front0 = None
        self.t_end = time.monotonic() + a.max_sec
        self.shots = []

    def on_odom(self, m):
        self.odom, self.t_odom = m, time.monotonic()
        if self.rec:
            self.odoms.append(self.pose())

    def on_scan(self, m):
        self.scan, self.t_scan = m, time.monotonic()
        if self.rec:
            self.scans.append(m)

    def on_img(self, m):
        if self.rec:
            self.imgs.append(m)

    def spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def pose(self):
        """시작 자세 기준 (앞, 왼쪽, 회전)."""
        p = self.odom.pose.pose
        if self.x0 is None:
            return 0.0, 0.0, 0.0
        dx, dy = p.position.x - self.x0, p.position.y - self.y0
        c, s = math.cos(self.yaw0), math.sin(self.yaw0)
        return c * dx + s * dy, -s * dx + c * dy, wrap(yaw_of(p.orientation) - self.yaw0)

    def send(self, v, w):
        if self.pub is None:
            return
        if self.stamped:
            m = TwistStamped()
            m.header.stamp = self.n.get_clock().now().to_msg()
            t = m.twist
        else:
            m = t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.send(0, 0)
            time.sleep(0.02)

    def guard(self, v):
        """한 번이라도 걸리면 Abort. v: 지금 내는 직진 속도 (뒤로면 음수)."""
        now = time.monotonic()
        if os.path.exists(STOP_FILE):
            raise Abort(f'{STOP_FILE} 있음')
        if now > self.t_end:
            raise Abort('시간 초과')
        if now - self.t_odom > 0.4 or now - self.t_scan > 0.6:
            raise Abort('센서 끊김 (/odom 또는 /scan)')
        x, y, th = self.pose()
        if not (-self.a.back - 0.04 < x < 0.03) or abs(y) > 0.06 or abs(th) > math.radians(23):
            raise Abort(f'범위 이탈 x={x:.3f} y={y:.3f} yaw={math.degrees(th):.1f}')
        around = min(sector_min(self.scan, d, 30) for d in range(0, 360, 60))
        if around < 0.23:
            raise Abort(f'둘레 장애물 {around:.2f}m')
        if v < 0 and rear_gap(self.scan) < 0.32:
            raise Abort('뒤쪽 장애물')
        if v > 0 and sector_min(self.scan, 0, 20) < self.front0 - 0.05:
            raise Abort('앞쪽 장애물 (시작 자리보다 가까움)')

    def drive_to(self, x_goal):
        t0 = time.monotonic()
        while True:
            self.spin(0.05)
            x, _, th = self.pose()
            e = x_goal - x
            if abs(e) < 0.004:
                break
            if time.monotonic() - t0 > 25:
                raise Abort('직진이 끝나지 않음')
            v = math.copysign(min(0.05, max(0.012, 0.6 * abs(e))), e)
            self.guard(v)
            self.send(v, max(-0.2, min(0.2, -1.0 * th)))
        self.stop()

    def turn_to(self, th_goal):
        t0 = time.monotonic()
        while True:
            self.spin(0.05)
            e = wrap(th_goal - self.pose()[2])
            if abs(e) < math.radians(0.5):
                break
            if time.monotonic() - t0 > 15:
                raise Abort('회전이 끝나지 않음')
            self.guard(0)
            self.send(0, math.copysign(min(0.25, max(0.06, 1.2 * abs(e))), e))
        self.stop()

    def shoot(self, hold):
        self.spin(0.8)                       # 멈춘 뒤 흔들림·영상 지연이 빠질 때까지
        self.imgs, self.scans, self.odoms = [], [], []
        t_ros = self.n.get_clock().now().nanoseconds * 1e-9
        self.rec = True
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.5:
            self.spin(0.05)
            self.guard(0)
            good = [m for m in self.imgs if stamp(m) > t_ros]
            if len(good) >= 3 and len(self.scans) >= 4:
                break
        self.rec = False
        good = [m for m in self.imgs if stamp(m) > t_ros][:3]
        if not good or not self.scans or not self.odoms:
            raise Abort('촬영 실패 (카메라 프레임 없음)')
        k = len(self.shots)
        files = []
        for j, m in enumerate(good):
            files.append(f's{k:02d}_{j}.jpg')
            with open(os.path.join(self.a.out, files[-1]), 'wb') as f:
                f.write(bytes(m.data))
        s = self.scans[0]
        pose = [sum(p[i] for p in self.odoms) / len(self.odoms) for i in range(3)]
        self.shots.append({'pose': pose, 'hold': int(hold), 'images': files, 'angle_min': s.angle_min, 'angle_inc': s.angle_increment,
                           'scans': [[r if math.isfinite(r) else 0.0 for r in m.ranges] for m in self.scans[:4]]})
        self.save()
        print(f'  촬영 {k:2d} {"검증" if hold else "보정"}  x={pose[0]:+.3f} yaw={math.degrees(pose[2]):+.1f}', flush=True)

    def save(self):
        with open(os.path.join(self.a.out, 'shots.json'), 'w') as f:
            json.dump({'front0': self.front0, 'shots': self.shots}, f)

    def plan(self):
        """[(뒤로 간 거리, [각도...], 검증용?)]"""
        def angles(back, fracs):
            z = max(0.2, self.front0 + back - CAM_FROM_LIDAR)
            lim = min(18.0, 25.0 - math.degrees(math.atan(0.10 / z)))   # 마커가 화면 안에 남는 각도
            return [round(lim * f, 1) for f in fracs]
        n = self.a.stations
        go = [self.a.back * i / (n - 1) for i in range(n)]
        out = [(b, angles(b, (0, .5, 1, -.5, -1)), 0) for b in go]
        mid = [(p + q) / 2 for p, q in zip(go, go[1:])][::-1]
        return out + [(b, angles(b, (0, .7, -.7)), 1) for b in mid]

    def run(self):
        self.spin(3.0)
        if self.odom is None or self.scan is None:
            raise Abort('/odom 또는 /scan 이 안 들어옴')
        self.rec = True
        self.spin(1.5)
        self.rec = False
        if not self.imgs:
            raise Abort('카메라 프레임이 안 들어옴')
        p = self.odom.pose.pose
        self.x0, self.y0, self.yaw0 = p.position.x, p.position.y, yaw_of(p.orientation)
        self.front0 = sector_min(self.scan, 0, 20)
        rear = rear_gap(self.scan)
        n_pub = self.n.count_publishers('/cmd_vel')
        print(f'앞 {self.front0:.2f}m, 뒤 {rear:.2f}m, 영상 {len(self.imgs)}장, 다른 cmd_vel 발행자 {n_pub}개')
        plan = self.plan()
        for b, th, h in plan:
            print(f'  뒤로 {b:.3f}m  각도 {th}  {"검증" if h else "보정"}')
        if not 0.40 < self.front0 < 1.5:
            raise Abort('앞 벽까지 0.40~1.5m 가 아님')
        if rear < self.a.back + 0.35:
            raise Abort(f'뒤 공간 부족 (필요 {self.a.back + 0.35:.2f}m)')
        if n_pub:
            raise Abort('다른 노드가 cmd_vel 을 내고 있음')
        if not self.a.go:
            print('점검만 했음. 움직이려면 --go')
            return
        types = dict(self.n.get_topic_names_and_types()).get('/cmd_vel', [])
        self.stamped = 'geometry_msgs/msg/TwistStamped' in types
        self.pub = self.n.create_publisher(TwistStamped if self.stamped else Twist, '/cmd_vel', 10)
        self.spin(1.0)
        for b, ths, hold in plan:
            self.turn_to(0.0)
            self.drive_to(-b)
            for th in ths:
                self.turn_to(math.radians(th))
                self.shoot(hold)
        self.turn_to(0.0)
        print(f'끝. {len(self.shots)}곳 촬영')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--back', type=float, default=0.60)
    ap.add_argument('--stations', type=int, default=5)
    ap.add_argument('--max-sec', type=float, default=420)
    ap.add_argument('--go', action='store_true')
    a = ap.parse_args()
    if not (0.1 <= a.back <= 0.60 and a.stations >= 2):
        ap.error('--back 0.1~0.60, --stations 2 이상')
    os.makedirs(a.out, exist_ok=True)

    def on_signal(*_):
        raise Abort('중지 신호')
    # rclpy 가 신호를 먼저 받으면 정지 명령을 보내기 전에 컨텍스트가 닫히므로 직접 처리
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, on_signal)
    c = Collector(a)
    rc = 0
    try:
        c.run()
    except Abort as e:
        print(f'중단: {e}', flush=True)
        rc = 1
    finally:
        c.stop()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())

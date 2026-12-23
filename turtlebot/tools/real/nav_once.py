#!/usr/bin/env python3
"""한 지점으로 자율주행 (nav_guarded.launch.py + Pi 의 nav_guard.py 필요).
    nav_once.py locate X Y YAW        # 대략 위치 근처에서 라이다를 지도에 맞춰 AMCL 초기 위치를 줌 (움직이지 않음)
    nav_once.py go X Y YAW [제한초]    # 이동. Ctrl+C 로 취소
"""
import math, os, sys, time
import cv2, numpy as np, rclpy, yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header
from tb3_nav.go_to import GoTo
from tb3_nav.rooms import RoomMap

M = os.path.realpath(os.path.expanduser('~/maps/current.yaml')); y = yaml.safe_load(open(M)); R = y['resolution']; OX, OY = y['origin'][:2]
im = cv2.imread(os.path.join(os.path.dirname(M), y['image']), 0); H, WD = im.shape
DT = cv2.distanceTransform((im >= 50).astype(np.uint8), cv2.DIST_L2, 5) * R


def fit(P, x, y, a):
    """라이다 점들이 지도 벽에서 떨어진 정도 (m, 0.2 상한 평균)."""
    c, s = math.cos(a), math.sin(a); u = ((x + c * P[:, 0] - s * P[:, 1] - OX) / R).astype(int); v = H - 1 - ((y + s * P[:, 0] + c * P[:, 1] - OY) / R).astype(int)
    k = (u >= 0) & (u < WD) & (v >= 0) & (v < H); d = np.full(len(P), .2); d[k] = np.minimum(DT[v[k], u[k]], .2); return d.mean()


def points(m):
    r = np.array(m.ranges); a = m.angle_min + np.arange(len(r)) * m.angle_increment; k = np.isfinite(r) & (r > .15) & (r < 3); return np.c_[r[k] * np.cos(a[k]) - .064, r[k] * np.sin(a[k])]


def main():
    cmd, x, yy, a = sys.argv[1], *map(float, sys.argv[2:5]); rclpy.init(); n = rclpy.create_node('nav_once'); S = []
    n.create_subscription(LaserScan, '/scan', lambda m: (S.append(m), S.__delitem__(slice(0, -5))), Q)
    nav = GoTo(n, RoomMap.load(M.replace('.yaml', '_rooms.yaml')), timeout_sec=float(sys.argv[5]) if len(sys.argv) > 5 else 60.0)
    beat = n.create_publisher(Header, '/nav_beat', 1); n.create_timer(.1, lambda: beat.publish(Header(stamp=n.get_clock().now().to_msg())))

    def spin(t):
        e = time.monotonic() + t
        while time.monotonic() < e: rclpy.spin_once(n, timeout_sec=.02)
    e = time.monotonic() + 12
    while time.monotonic() < e and not (S and nav.pose()): spin(.2)
    spin(1)
    if not S: raise SystemExit('/scan 이 안 들어옴')
    if cmd == 'locate':
        P = points(S[-1]); best = min((fit(P, x + i * .025, yy + j * .025, a + k * .035), x + i * .025, yy + j * .025, a + k * .035) for i in range(-8, 9) for j in range(-8, 9) for k in range(-9, 10))
        print('위치 [%.3f, %.3f] 방향 %.1f도, 벽 오차 평균 %.1fcm' % (*best[1:3], math.degrees(best[3]), 100 * best[0]))
        if best[0] > .05: raise SystemExit('지도와 잘 안 맞음 → 중단')
        pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1); m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; p = m.pose.pose
        p.position.x, p.position.y, p.orientation.z, p.orientation.w = best[1], best[2], math.sin(best[3] / 2), math.cos(best[3] / 2); m.pose.covariance[0] = m.pose.covariance[7] = .01; m.pose.covariance[35] = .01
        spin(1); m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m); spin(3); q = nav.pose(); print('AMCL 위치', q and [round(v, 3) for v in q])
        if not q or math.dist(q[:2], best[1:3]) > .1: raise SystemExit('AMCL 이 위치를 받지 않음')
        return
    q = nav.pose(); f = fit(points(S[-1]), *q) if q else 9
    print('출발', q and [round(v, 2) for v in q], '벽 오차 %.1fcm' % (100 * f), flush=True)
    if f > .06: raise SystemExit('위치가 지도와 안 맞음 → 출발 안 함')
    nav.go_to((x, yy), yaw=a); t0 = time.monotonic()
    try:
        while nav.state == 'moving':
            spin(2); q = nav.pose(); print('  %4.1fs %s 벽 오차 %.1fcm' % (time.monotonic() - t0, [round(v, 2) for v in q], 100 * fit(points(S[-1]), *q)), flush=True)
    finally:
        if nav.state == 'moving': nav.cancel(); spin(1)
    spin(.5); q = nav.pose(); print('결과:', nav.state, nav.error or '', '위치', [round(v, 2) for v in q], '목표까지 %.2fm, 방향 차 %.0f도, %.0f초' % (math.dist(q[:2], (x, yy)), math.degrees(math.remainder(a - q[2], 2 * math.pi)), time.monotonic() - t0))
    raise SystemExit(0 if nav.state == 'arrived' else 1)


if __name__ == '__main__':
    main()

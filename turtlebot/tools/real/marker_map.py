"""지도를 그리는 동안 HOME 마커와 주요 자리를 지도 좌표로 기록한다 (map.sh 가 부름).

    marker_map.py watch                 # map.sh start 가 띄움. 마커가 보일 때마다 위치를 모아 marker.json 에 저장, RViz 에 표시
    marker_map.py mark living|bedroom|med   # 지금 로봇이 서 있는 자리를 기록
    marker_map.py apply <rooms.yaml>    # map.sh save 가 부름. dock.front, room_goals, med_spot 을 채움

방향은 카메라(장착 각도 보정 포함), 거리와 벽 방향은 라이다로 구한다 → 마커 인쇄 크기를 몰라도 되고, 크기는 헛인식 거르기에만 쓴다.
"""
import json
import math
import os
import re
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '../../ros2_ws/src/tb3_core')]
import calib_solve as C  # noqa: E402

OUT = os.path.join(os.path.expanduser(os.environ.get('TB3_REAL_OUT', '~/tb3_real_out')), 'marker.json')
SIZES = (0.08, 0.10, 0.19)        # 쓰는 인쇄 크기 (m)
DOCK_DIST = 0.545           # 마커 벽에서 HOME 대기 지점까지 (home-01_rooms.yaml 과 같은 값)


def locate(M, pts, cam):
    """마커 위치 M(단위 정사각형→px)과 라이다 점(로봇 좌표) → (마커 xy, 벽 방향 각도, 추정 크기). 못 구하면 None."""
    c = C.cv2.perspectiveTransform(np.float32([[[.5, .5], [0, .5], [1, .5], [.5, 0], [.5, 1]]]), M)[0]
    f = 320 / math.tan(cam['camera_hfov'] / 2)
    a = cam['camera_yaw'] - math.atan((c[0, 0] - 320) / f)
    o, d = np.array([cam['camera_x'], cam['camera_y']]), np.array([math.cos(a), math.sin(a)])
    rel = pts - o
    along, side = rel @ d, abs(rel @ np.array([-d[1], d[0]]))
    P = pts[(along > 0.05) & (along < 2.0) & (side < 0.15)]
    if len(P) < 8:
        return None
    best, rng = None, np.random.default_rng(0)
    for _ in range(100):
        i, j = rng.choice(len(P), 2, replace=False)
        t = P[j] - P[i]
        L = np.hypot(*t)
        if L > 0.05:
            ok = abs((P - P[i]) @ np.array([t[1], -t[0]])) / L < 0.01
            best = ok if best is None or ok.sum() > best.sum() else best
    if best is None or best.sum() < 0.7 * len(P):
        return None
    m = P[best].mean(0)
    n = np.linalg.svd(P[best] - m)[2][1]
    n = n if n @ d > 0 else -n
    if n @ d < 0.5:                                  # 60도 넘게 비스듬하면 부정확
        return None
    dist = (m - o) @ n / (d @ n)
    size = dist * math.cos(a - cam['camera_yaw']) * np.linalg.norm(c[3] - c[4]) / f
    return o + dist * d, math.atan2(n[1], n[0]), size


def tf_xyyaw(t):
    q = t.transform.rotation
    return np.array([t.transform.translation.x, t.transform.translation.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]])


def load():
    return json.load(open(OUT)) if os.path.exists(OUT) else {}


def store(**kw):
    d = load()
    d.update(kw)
    with open(OUT + '.tmp', 'w') as f:
        json.dump(d, f, indent=1)
    os.replace(OUT + '.tmp', OUT)


def ros():
    import rclpy
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    n = rclpy.create_node('tb3_marker_map')
    b = Buffer()
    return rclpy, n, b, TransformListener(b, n)


def watch():
    rclpy, n, buf, _l = ros()
    from geometry_msgs.msg import Point
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage, LaserScan
    from visualization_msgs.msg import Marker
    from sensors_check import cam_params
    cam, box, found = cam_params(), {}, []
    n.create_subscription(CompressedImage, '/camera/image_raw/compressed', lambda m: box.__setitem__('i', m), qos_profile_sensor_data)
    n.create_subscription(LaserScan, '/scan_fixed', lambda m: box.__setitem__('s', m), qos_profile_sensor_data)
    pub = n.create_publisher(Marker, '/home_marker', 1)
    last_yaw, M, said = None, None, 0.0
    print('마커 찾는 중', flush=True)
    while rclpy.ok():
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.05)
        im, sc = box.pop('i', None), box.get('s')
        if im is None or sc is None:
            continue
        try:
            base = tf_xyyaw(buf.lookup_transform('odom', 'base_footprint', Time.from_msg(im.header.stamp)))
            m2o = tf_xyyaw(buf.lookup_transform('map', 'odom', Time()))
        except Exception:
            continue
        turning = last_yaw is None or abs(math.remainder(base[2] - last_yaw, 2 * math.pi)) > 0.03
        last_yaw = base[2]
        if turning or abs((Time.from_msg(im.header.stamp) - Time.from_msg(sc.header.stamp)).nanoseconds) > 0.2e9:
            continue                                 # 돌고 있을 때는 영상과 라이다 시각 차이가 오차가 됨
        img = C.cv2.imdecode(np.frombuffer(im.data, np.uint8), C.cv2.IMREAD_COLOR)
        _, M = C.detect(img, M)
        if M is None:
            continue
        r = np.array(sc.ranges)
        a = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        k = np.isfinite(r) & (r > 0.13) & (r < 2.5)
        hit = locate(M, np.c_[r[k] * np.cos(a[k]) + C.LIDAR_X, r[k] * np.sin(a[k])], cam)
        if hit is None or min(abs(hit[2] / s - 1) for s in SIZES) > 0.15:
            continue
        found.append(compose(compose(m2o, base), np.array([*hit[0], hit[1]])))
        v = np.array(found[-15:])                    # 지도가 고쳐지면 옛 값은 어긋나므로 최근 것만
        yaw = math.atan2(np.median(np.sin(v[:, 2])), np.median(np.cos(v[:, 2])))
        x, y = np.median(v[:, :2], axis=0)
        spread = float(np.hypot(*(v[:, :2] - [x, y]).T).max())
        store(marker={'x': float(x), 'y': float(y), 'yaw': yaw, 'count': len(found), 'spread': spread, 'size': float(hit[2])})
        mk = Marker()
        mk.header.frame_id, mk.type, mk.scale.x, mk.scale.y, mk.scale.z = 'map', Marker.ARROW, 0.03, 0.08, 0.08
        mk.color.r, mk.color.b, mk.color.a = 1.0, 1.0, 1.0
        mk.pose.orientation.w = 1.0
        mk.points = [Point(x=x - 0.3 * math.cos(yaw), y=y - 0.3 * math.sin(yaw), z=0.1), Point(x=float(x), y=float(y), z=0.1)]
        pub.publish(mk)
        if time.monotonic() - said > 5:
            said = time.monotonic()
            print(f'마커 [{x:.3f}, {y:.3f}] 벽 방향 {math.degrees(yaw):.1f}도, {len(found)}번 봄, 흩어짐 {1000 * spread:.0f}mm, '
                  f'크기 {100 * hit[2]:.1f}cm', flush=True)


def mark(name):
    if name not in ('living', 'bedroom', 'med'):
        raise SystemExit('이름은 living, bedroom, med 중 하나')
    rclpy, n, buf, _l = ros()
    from rclpy.time import Time
    end = time.monotonic() + 6
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
        if buf.can_transform('map', 'base_footprint', Time()):
            p = tf_xyyaw(buf.lookup_transform('map', 'base_footprint', Time()))
            store(**{name: [round(float(p[0]), 2), round(float(p[1]), 2)]})
            print(f'{"사람(마네킹)이 설" if name == "med" else name} 자리 기록: [{p[0]:.2f}, {p[1]:.2f}]  (map.sh save 때 방 구역 파일에 들어감)')
            return
    raise SystemExit('로봇의 지도 위치를 모름 (SLAM 이 켜져 있나요?)')


def fill(text, d):
    """방 구역 파일 글자에서 해당 줄의 숫자만 바꾼다 (주석 유지). (새 글자, 바꾼 것 목록)."""
    done = []

    def sub(pat, val, name):
        nonlocal text
        text, k = re.subn(pat, lambda m: m.group(1) + val, text, count=1, flags=re.M)
        if k:
            done.append(f'{name} = {val}')
    if 'marker' in d:
        m = d['marker']
        x, y = m['x'] - DOCK_DIST * math.cos(m['yaw']), m['y'] - DOCK_DIST * math.sin(m['yaw'])
        sub(r'^(  front: )\[[^\]]*\]', f'[{x:.3f}, {y:.3f}, {m["yaw"]:.4f}]', 'dock.front')
    for k in ('living', 'bedroom'):
        if k in d:
            sub(rf'^(  {k}: +)\[ *-?\d[^\]]*\]', f'[{d[k][0]:.2f}, {d[k][1]:.2f}]', f'room_goals.{k}')
    if 'med' in d:
        sub(r'^(med_spot: )\[[^\]]*\]', f'[{d["med"][0]:.2f}, {d["med"][1]:.2f}]', 'med_spot')
    return text, done


def apply(path):
    d = load()
    text, done = fill(open(path, encoding='utf-8').read(), d)
    open(path, 'w', encoding='utf-8').write(text)
    print('자동으로 채움: ' + (', '.join(done) or '없음'))
    m = d.get('marker')
    if m is None:
        print('경고: HOME 마커를 한 번도 못 봄 → dock.front 는 아직 이전 값')
    elif m['count'] < 5 or m['spread'] > 0.05:
        print(f'경고: 마커 위치가 불확실함 ({m["count"]}번 봄, 흩어짐 {1000 * m["spread"]:.0f}mm). 마커 앞에 5초쯤 멈춘 뒤 다시 저장')
    print('아직 직접 고쳐야 함: ' + ', '.join(['rooms(방 경계)', 'lying_allowed_zones(침대)'] +
                                    [n for k, n in (('living', 'room_goals.living'), ('bedroom', 'room_goals.bedroom'), ('med', 'med_spot')) if k not in d]))


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    try:
        if cmd == 'watch':
            watch()
        elif cmd == 'mark' and len(sys.argv) > 2:
            mark(sys.argv[2])
        elif cmd == 'apply' and len(sys.argv) > 2:
            apply(sys.argv[2])
        else:
            raise SystemExit(__doc__)
    except KeyboardInterrupt:
        pass

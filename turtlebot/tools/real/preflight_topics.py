"""preflight.sh 의 ROS 부분: 토픽 주기, 발행자 수, TF, Pi↔노트북 시계 차이를 한 번에 잰다.

    python3 preflight_topics.py [--sec 5] [--cam /camera/image_raw/compressed]
출력 한 줄 = 'OK|WARN|FAIL<TAB>항목<TAB>설명'. 종료 코드 = FAIL 개수.
"""
import argparse
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from rosidl_runtime_py.utilities import get_message
import tf2_ros

# 토픽, 최소 Hz, 필수 여부, 시계 비교에 쓸지(header.stamp 있음)
CHECKS = [
    ('/scan', 4.0, True, True),            # LDS-01/02 약 5Hz
    ('/odom', 10.0, True, True),
    ('/imu', 10.0, False, True),
    ('/joint_states', 5.0, False, True),
    ('/battery_state', 0.3, False, True),
    ('/tf', 10.0, True, False),
    (None, 5.0, True, True),               # 카메라 (--cam)
]
TF_PAIRS = [('odom', 'base_footprint', True), ('base_footprint', 'base_scan', True), ('map', 'odom', False)]

results = []


def out(level, name, msg):
    results.append(level)
    print(f'{level}\t{name}\t{msg}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sec', type=float, default=5.0)
    ap.add_argument('--cam', default='/camera/image_raw/compressed')
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('tb3_preflight')
    tfbuf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tfbuf, node)

    # 발견 대기 (DDS 탐색 1~2초)
    end = time.time() + 2.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    types = dict((n, t[0]) for n, t in node.get_topic_names_and_types())

    if '/clock' in types:
        out('WARN', '/clock', '시뮬 시계가 같은 도메인에 있음 (Gazebo 가 켜져 있거나 다른 팀 시뮬?) → use_sim_time 노드가 엉뚱한 시계를 따름')
    for t in ('/cmd_vel', '/scan'):
        if t in types:
            n = len(node.get_publishers_info_by_topic(t)) if t == '/scan' else len(node.get_subscriptions_info_by_topic(t))
            if t == '/scan' and n > 1:
                out('WARN', t, f'발행자 {n}개: 같은 ROS_DOMAIN_ID 에 다른 로봇이 있을 수 있음')

    stats = {}
    subs = []
    for topic, hz, req, stamped in CHECKS:
        topic = topic or a.cam
        if topic not in types:
            out('FAIL' if req else 'WARN', topic, '토픽 없음 (Pi 쪽 노드 / ROS_DOMAIN_ID / 네트워크 확인)')
            continue
        st = stats[topic] = {'n': 0, 'skew': [], 'hz': hz, 'req': req}

        def cb(msg, st=st, stamped=stamped):
            st['n'] += 1
            if stamped and hasattr(msg, 'header'):
                s = Time.from_msg(msg.header.stamp)
                if s.nanoseconds > 0:
                    st['skew'].append((node.get_clock().now() - s).nanoseconds / 1e9)
        subs.append(node.create_subscription(get_message(types[topic]), topic, cb, qos_profile_sensor_data))

    t0 = time.time()
    while time.time() - t0 < a.sec:
        rclpy.spin_once(node, timeout_sec=0.05)
    dt = time.time() - t0

    skews = []
    for topic, st in stats.items():
        hz = st['n'] / dt
        lvl = 'OK' if hz >= st['hz'] else ('FAIL' if st['req'] else 'WARN')
        if st['n'] == 0:
            lvl = 'FAIL' if st['req'] else 'WARN'
        out(lvl, topic, f'{hz:.1f} Hz (기준 ≥{st["hz"]:g})')
        if st['skew']:
            skews.append((topic, statistics.median(st['skew'])))

    # 시계: 노트북 now - 메시지 stamp. 네트워크 지연(수십 ms)이 섞이므로 0.1초 이하는 정상
    if '/clock' in types:
        out('WARN', 'clock', '/clock 이 있어 stamp 가 시뮬 시각 → 시계 차이 측정 생략')
    elif skews:
        topic, sk = max(skews, key=lambda x: abs(x[1]))
        detail = ', '.join(f'{t} {s * 1000:+.0f}ms' for t, s in skews)
        if abs(sk) > 0.5:
            out('FAIL', 'clock', f'Pi↔노트북 시계 차이 큼: {detail}. 음수면 Pi 시계가 빠름. '
                'AMCL·costmap 이 TF extrapolation 오류를 냄 → 두 PC 모두 chrony/NTP 동기화')
        elif abs(sk) > 0.1:
            out('WARN', 'clock', f'시계 차이(지연 포함) {detail}')
        else:
            out('OK', 'clock', f'시계 차이(지연 포함) {detail}')
    else:
        out('WARN', 'clock', 'stamp 있는 토픽을 못 받아 시계 차이를 못 잼')

    for parent, child, req in TF_PAIRS:
        try:
            tr = tfbuf.lookup_transform(parent, child, Time(), timeout=Duration(seconds=0.5))
            age = (node.get_clock().now() - Time.from_msg(tr.header.stamp)).nanoseconds / 1e9
            static = tr.header.stamp.sec == 0 and tr.header.stamp.nanosec == 0
            out('OK', f'TF {parent}→{child}', 'static' if static else f'최근 {age:.2f}s 전')
        except Exception as e:  # noqa: BLE001
            hint = '(NAV2/AMCL 이 아직 안 떴으면 정상)' if not req else '(Pi bringup·robot_state_publisher 확인)'
            out('FAIL' if req else 'WARN', f'TF {parent}→{child}', f'{type(e).__name__} {hint}')

    node.destroy_node()
    rclpy.shutdown()
    return results.count('FAIL')


if __name__ == '__main__':
    raise SystemExit(main())

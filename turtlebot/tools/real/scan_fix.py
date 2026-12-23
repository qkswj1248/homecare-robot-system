"""라이다 점 개수를 고정해 /scan → /scan_fixed 로 다시 보낸다 (map.sh 가 SLAM 앞에 띄움).

LDS-03(coin_d4) 은 한 바퀴 점이 398~400개로 바뀌는데, slam_toolbox 는 첫 스캔과 개수가 다른 스캔을 버린다
(2026-12-21 실측: 약 76% 가 버려짐). 각 점을 같은 각도의 칸 400개에 옮기고, 빈 칸은 '측정 없음'(inf)으로 둔다.
"""
import math

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

N = 400
INC = 2 * math.pi / N


def resample(ranges, angle_min, angle_inc, n=N):
    """각도별 칸 n개로 옮긴다. 한 칸에 여러 점이면 가까운 값 (장애물을 놓치지 않게)."""
    out = [math.inf] * n
    for i, r in enumerate(ranges):
        if math.isfinite(r) and r > 0.0:
            k = int(round((angle_min + i * angle_inc) / (2 * math.pi / n))) % n
            out[k] = min(out[k], r)
    return out


def main():
    rclpy.init()
    node = rclpy.create_node('tb3_scan_fix')
    pub = node.create_publisher(LaserScan, '/scan_fixed', 10)

    def cb(m):
        if len(m.ranges) < 2:
            return
        m.ranges = resample(m.ranges, m.angle_min, m.angle_increment)
        m.intensities = []
        m.angle_min, m.angle_increment, m.angle_max = 0.0, INC, INC * (N - 1)
        m.time_increment = m.scan_time / N if m.scan_time > 0 else 0.0
        pub.publish(m)

    node.create_subscription(LaserScan, '/scan', cb, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

"""터미널에서 go_to 한 번 실행.

    ros2 run tb3_nav go_to bedroom
    ros2 run tb3_nav go_to 1.2 -0.5            # 좌표 (yaw 는 이동 방향)
    ros2 run tb3_nav go_to 1.2 -0.5 1.57       # 좌표 + yaw(rad)
    ros2 run tb3_nav go_to bedroom --cancel-after 3   # 3초 뒤 취소 (응급 전환 흉내)

이동하는 동안 1초마다 nav_state · pose · room · 남은 거리를 찍는다(heartbeat 에 들어갈 값들).
"""
import argparse
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args

from tb3_nav.common import DEFAULT_ROOMS, fmt_pose, spin_until, wait_for_pose
from tb3_nav.go_to import MOVING, GoTo
from tb3_nav.rooms import RoomMap


def main():
    ap = argparse.ArgumentParser(description='NAV2 go_to 한 번 실행')
    ap.add_argument('target', nargs='+', help='방 이름, 또는 x y [yaw]')
    ap.add_argument('--rooms', default=DEFAULT_ROOMS)
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--cancel-after', type=float, default=None)
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rooms = RoomMap.load(args.rooms)
    if len(args.target) == 1:
        target, yaw = args.target[0], None
    else:
        target = (float(args.target[0]), float(args.target[1]))
        yaw = float(args.target[2]) if len(args.target) > 2 else None

    rclpy.init()
    node = rclpy.create_node('go_to_cli')
    nav = GoTo(node, rooms, timeout_sec=args.timeout)
    if not wait_for_pose(node, nav):
        node.get_logger().warn('위치(map→base_footprint)가 아직 없음. AMCL 초기 위치를 확인하세요')

    t0 = time.monotonic()
    nav.go_to(target, yaw=yaw)
    last = 0.0
    while nav.state == MOVING:
        spin_until(node, lambda: False, 0.2)
        el = time.monotonic() - t0
        if el - last >= 1.0:
            last = el
            d = nav.distance_remaining
            print(f'  {el:5.1f}s nav_state={nav.state} pose={fmt_pose(nav.pose())} room={nav.room()} '
                  f'남은거리={"-" if d is None else f"{d:.2f}m"}', flush=True)
        if args.cancel_after is not None and el >= args.cancel_after:
            nav.cancel()
    print(f'결과: nav_state={nav.state} error={nav.error} pose={fmt_pose(nav.pose())} room={nav.room()}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if nav.state != 'failed' else 1


if __name__ == '__main__':
    sys.exit(main())

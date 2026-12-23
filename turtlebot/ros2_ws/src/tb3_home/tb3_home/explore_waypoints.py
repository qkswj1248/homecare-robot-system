#!/usr/bin/env python3
"""SLAM 지도 작성용 자동 순회 노드 (Step 1 전용).

teleop 으로 손으로 몰아도 되지만, 같은 경로를 반복 재현할 수 있게 방마다 경유점을 정해
NAV2 에 차례로 보낸다. 아직 지도가 비어 있는 곳(unknown)으로도 계획할 수 있도록
NAV2 planner 의 allow_unknown=true(turtlebot3 waffle.yaml 기본값)를 이용한다.

  - 경유점이 가구 안쪽 등 도달 불가면 실패로 기록하고 다음으로 넘어간다.
  - 마지막에 출발점 (0,0) 으로 돌아와 루프 클로저(처음 본 벽을 다시 보며 오차 보정)를 유도한다.
"""
import math
import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# 경유점은 YAML 파일에서 읽는다 (ROS 파라미터 waypoints_file). 형식: waypoints: [[방, x, y], ...]
DEFAULT_WAYPOINTS = os.path.join(get_package_share_directory('tb3_home'), 'config', 'explore_waypoints.yaml')

GOAL_TIMEOUT_SEC = 90.0


def make_pose(nav, x, y, yaw=0.0):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.declare_parameter('waypoints_file', DEFAULT_WAYPOINTS)
    path = nav.get_parameter('waypoints_file').value
    with open(path) as f:
        WAYPOINTS = [tuple(w) for w in yaml.safe_load(f)['waypoints']]
    nav.info(f'경유점 {len(WAYPOINTS)}개: {path}')
    # slam_toolbox 는 lifecycle 노드가 아니라서 amcl 대기(waitUntilNav2Active) 대신 bt_navigator 만 기다린다.
    nav._waitForNodeToActivate('bt_navigator')

    start = time.monotonic()
    results = []
    for i, (room, x, y) in enumerate(WAYPOINTS, 1):
        nav.info(f'[{i}/{len(WAYPOINTS)}] {room} ({x:.2f}, {y:.2f}) 로 이동')
        # 다음 경유점 방향을 바라보게 해서 불필요한 제자리 회전을 줄인다
        if i < len(WAYPOINTS):
            nx, ny = WAYPOINTS[i][1], WAYPOINTS[i][2]
            yaw = math.atan2(ny - y, nx - x)
        else:
            yaw = 0.0
        nav.goToPose(make_pose(nav, x, y, yaw))
        t0 = time.monotonic()
        while not nav.isTaskComplete():
            if time.monotonic() - t0 > GOAL_TIMEOUT_SEC:
                nav.cancelTask()
                break
            time.sleep(0.2)
        r = nav.getResult()
        ok = r == TaskResult.SUCCEEDED
        results.append((room, x, y, ok))
        nav.info(f'    → {"도착" if ok else "실패/취소"} ({time.monotonic() - t0:.1f}s)')

    total = time.monotonic() - start
    n_ok = sum(1 for *_, ok in results if ok)
    nav.info(f'순회 종료: {n_ok}/{len(results)} 성공, 총 {total:.0f}s (벽시계 기준)')
    for room, x, y, ok in results:
        if not ok:
            nav.warn(f'  실패 경유점: {room} ({x}, {y})')
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

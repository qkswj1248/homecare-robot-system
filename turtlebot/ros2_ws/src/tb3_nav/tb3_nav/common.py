"""CLI·테스트 노드가 같이 쓰는 작은 도구."""
import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory

DEFAULT_ROOMS = os.path.join(get_package_share_directory('tb3_home'), 'maps', 'home-01_rooms.yaml')


def spin_until(node, cond, timeout_sec):
    """cond() 가 참이 되거나 timeout 까지 node 를 돌린다(콜백 처리). 참이 됐으면 True."""
    end = time.monotonic() + timeout_sec
    while time.monotonic() < end:
        if cond():
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return cond()


def spin_for(node, sec):
    spin_until(node, lambda: False, sec)


def wait_for_pose(node, nav, timeout_sec=30.0):
    """AMCL 이 위치를 내기 시작할 때까지(map→base_footprint TF) 기다린다."""
    return spin_until(node, lambda: nav.pose() is not None, timeout_sec)


def fmt_pose(p):
    return 'null' if p is None else f'({p[0]:.2f}, {p[1]:.2f}, yaw {p[2]:.2f})'

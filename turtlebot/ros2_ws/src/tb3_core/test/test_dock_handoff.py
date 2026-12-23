"""독 앞에서 NAV2 의 방향 맞추기를 건너뛰고 독 정렬로 넘기기 (dock_handoff_dist, 12/21 실물에서 약 15초 헤맴)."""
from types import SimpleNamespace as NS

import pytest

pytest.importorskip('rclpy')
from tb3_core.robot_node import RobotNode  # noqa: E402


def node(dist, pose, state='moving'):
    calls = []
    nav = NS(state=state, pose=lambda: pose)
    nav.cancel = lambda: (calls.append('cancel'), setattr(nav, 'state', 'idle'))
    n = NS(dock_phase='to_front', dock_handoff_dist=dist, nav=nav, rooms=NS(dock_front=(-0.26, -0.16, -0.08)),
           cmd_pub=NS(publish=lambda t: calls.append(('cmd', t.linear.x, t.angular.z))), _aruco_obs='old', _dock_t0=None,
           _set_dock_camera=lambda on: calls.append('camera'), get_logger=lambda: NS(info=lambda *_: None),
           _dock_fail=lambda now, why: calls.append('fail'))
    RobotNode._dock_tick(n, 5.0)
    return n, calls


def test_hands_over_near_front_whatever_the_heading():
    n, calls = node(0.07, (-0.30, -0.12, 3.0))              # 5.7cm, 방향은 반대
    assert n.dock_phase == 'align' and n._dock_t0 == 5.0 and n._aruco_obs is None
    assert calls == ['cancel', ('cmd', 0.0, 0.0), 'camera']


def test_keeps_driving_when_far_unknown_pose_or_off():
    for dist, pose in ((0.07, (-0.40, -0.16, 0.0)), (0.07, None), (0.0, (-0.26, -0.16, 0.0))):
        n, calls = node(dist, pose)
        assert n.dock_phase == 'to_front' and calls == [], (dist, pose)


def test_arrived_and_failed_unchanged():
    assert node(0.07, (0.5, 0.5, 0.0), 'arrived')[0].dock_phase == 'align'
    assert node(0.07, (0.5, 0.5, 0.0), 'failed')[1] == ['fail']

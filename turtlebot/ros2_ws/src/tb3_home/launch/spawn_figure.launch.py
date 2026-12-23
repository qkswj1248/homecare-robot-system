"""실행 중인 Gazebo 에 175mm 마네킹을 놓는다 (sim_home.launch.py 를 먼저 띄울 것).

    ros2 launch tb3_home spawn_figure.launch.py pose:=lying_side x:=0.6 y:=0.0 yaw:=1.57
    ros2 launch tb3_home spawn_figure.launch.py pose:=standing x:=0.6 y:=0.0 yaw:=3.14 name:=fig2

인자 의미 (map 좌표 == 월드 좌표)
  pose : standing / lying_back(얼굴 위) / lying_front(엎드림) / lying_side(옆으로)
  x, y : 몸 중심의 바닥 위치 (m)
  yaw  : standing 이면 얼굴이 보는 방향, lying_* 이면 머리가 향하는 방향 (rad, +x=0, 반시계 +)
  예) 로봇이 (0,0)에서 +x 를 보고 있을 때
      lying_side yaw:=1.57  → 몸이 화면 가로, 머리 왼쪽 (옆에서 본 누운 사람, 인식 쉬움)
      lying_back yaw:=3.14  → 머리가 카메라 쪽 (단축, 시뮬 마네킹은 sitting 오판)
      lying_back yaw:=0     → 발이 카메라 쪽 ('서 있음'으로 오판되던 자세)
치우기: ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: figure}"
"""
import math
import os

import numpy as np
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 메시 경계 (m): x ±0.0419(어깨 폭), y ±0.0239(두께, +y 얼굴), z 0~0.1747(키)
HALF = np.array([0.0419, 0.0239])
HEIGHT = 0.1747


def rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


BASE = {                                   # 모델을 어떻게 눕히나 (yaw 적용 전)
    'standing': np.eye(3),
    'lying_back': rx(math.pi / 2),         # 머리 -y, 얼굴 +z(위)
    'lying_front': rx(-math.pi / 2),       # 머리 +y, 얼굴 -z(아래)
    'lying_side': ry(math.pi / 2) @ rx(math.pi / 2),   # 머리 -y, 얼굴 +x(옆)
}


def figure_pose(pose, x, y, yaw):
    """몸 중심·방향 → spawn 인자 (발 원점 x, y, z, roll, pitch, yaw)."""
    B = BASE[pose]
    # '방향' 기준 벡터: standing 은 얼굴(+y), 누운 자세는 머리(+z)
    ref = B @ (np.array([0, 1, 0]) if pose == 'standing' else np.array([0, 0, 1]))
    R = rz(yaw - math.atan2(ref[1], ref[0])) @ B
    corners = np.array([[sx * HALF[0], sy * HALF[1], z] for sx in (-1, 1) for sy in (-1, 1) for z in (0, HEIGHT)])
    w = corners @ R.T
    lift = -w[:, 2].min()                          # 바닥 아래로 들어가지 않게
    center = (w.max(0) + w.min(0)) / 2             # 원점(발) 기준 몸 중심
    ox, oy = x - center[0], y - center[1]
    # 회전행렬 → RPY (R = Rz(Y) Ry(P) Rx(R), Gazebo 규약)
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw_ = math.atan2(R[1, 0], R[0, 0])
    return ox, oy, lift, roll, pitch, yaw_


def _spawn(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    pose = lc('pose')
    if pose not in BASE:
        raise RuntimeError(f'pose 는 {list(BASE)} 중 하나: {pose}')
    ox, oy, oz, r, p, yw = figure_pose(pose, float(lc('x')), float(lc('y')), float(lc('yaw')))
    sdf = os.path.join(get_package_share_directory('tb3_home'), 'models', 'mannequin_175', 'model.sdf')
    args = ['-entity', lc('name'), '-file', sdf, '-timeout', '60']
    oz += float(lc('z'))                           # 바닥 높이 (침대·소파 위에 눕힐 때 가구 높이)
    for k, v in zip(('-x', '-y', '-z', '-R', '-P', '-Y'), (ox, oy, oz + 0.001, r, p, yw)):
        args += [k, f'{v:.4f}']
    return [Node(package='gazebo_ros', executable='spawn_entity.py', output='screen', arguments=args)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('pose', default_value='lying_side'),
        DeclareLaunchArgument('x', default_value='0.6'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),
        DeclareLaunchArgument('z', default_value='0.0', description='바닥 높이 (침대 위 0.15)'),
        DeclareLaunchArgument('name', default_value='figure'),
        OpaqueFunction(function=_spawn),
    ])

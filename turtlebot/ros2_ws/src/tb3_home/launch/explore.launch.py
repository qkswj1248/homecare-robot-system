"""SLAM 중 자동 주행으로 맵 그리기 (teleop 대신).

slam.launch.py 가 떠 있는 상태에서 실행한다.
  1) NAV2 (map_server·amcl 없이) — 지도/위치는 slam_toolbox 가 제공
  2) explore_waypoints 노드 — 방마다 정해 둔 지점을 순서대로 방문

    ros2 launch tb3_home explore.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
    # 데모 아레나에 맞춘 NAV2 설정 (TurtleBot3 waffle.yaml 에서 inflation 등만 조정)
    nav2_params = os.path.join(get_package_share_directory('tb3_home'), 'config', 'nav2_params.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={'use_sim_time': use_sim_time,
                              'params_file': nav2_params,
                              'autostart': 'true'}.items()),
        # NAV2 가 뜰 시간을 조금 준 뒤 순회 시작 (노드 안에서도 bt_navigator 활성화를 기다림)
        TimerAction(period=5.0, actions=[
            Node(package='tb3_home', executable='explore_waypoints', output='screen',
                 parameters=[{'use_sim_time': use_sim_time}]),
        ]),
    ])

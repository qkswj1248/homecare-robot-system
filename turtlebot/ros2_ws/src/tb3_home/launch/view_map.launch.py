"""저장한 맵을 map_server 로 다시 불러와 RViz2 에 띄운다 (Step 1 완료 기준 3번 확인용).

    ros2 launch tb3_home view_map.launch.py
    ros2 launch tb3_home view_map.launch.py map:=/절대/경로/home-01.yaml rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tb3_home')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'home-01.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        # map_server 는 lifecycle 노드: configure → activate 를 거쳐야 /map 을 내보낸다
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'map.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

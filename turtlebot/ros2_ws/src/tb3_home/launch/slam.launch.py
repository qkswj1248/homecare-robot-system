"""slam_toolbox(online async)로 지도 작성.

    ros2 launch tb3_home slam.launch.py                    # 시뮬
    ros2 launch tb3_home slam.launch.py use_sim_time:=false  # 실물 (12/21)

slam_toolbox 는 /scan + TF(odom→base_footprint)를 받아
  - /map (점유 격자)
  - TF map→odom (바퀴 오도메트리 누적 오차 보정값)
을 내보낸다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('tb3_home'), 'config', 'slam_toolbox.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),   # 실물은 /scan_fixed (tools/real/scan_fix.py)
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time, 'scan_topic': LaunchConfiguration('scan_topic')}],
        ),
    ])

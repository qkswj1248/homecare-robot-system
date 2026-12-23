"""NAV2 를 띄우되 속도 명령을 모두 /cmd_vel_laptop 으로 보낸다 (Pi 의 nav_guard.py 가 검사 후 /cmd_vel 로 냄)."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        GroupAction([
            SetRemap('cmd_vel', 'cmd_vel_nav'), SetRemap('cmd_vel_smoothed', 'cmd_vel_laptop'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('nav2_bringup'), 'launch', 'bringup_launch.py')),
                                     launch_arguments={'use_sim_time': 'false', 'map': LaunchConfiguration('map'), 'slam': 'False', 'autostart': 'true', 'use_composition': 'True',
                                                       'params_file': os.path.join(share('tb3_home'), 'config', 'nav2_params.yaml')}.items())])])

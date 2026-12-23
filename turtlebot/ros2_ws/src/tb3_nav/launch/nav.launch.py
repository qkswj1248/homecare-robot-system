"""저장된 맵으로 NAV2 실행 (AMCL 위치 추정 + 경로 계획·주행).

시뮬:  ros2 launch tb3_home sim_home.launch.py      (터미널 1, Gazebo + 로봇)
       ros2 launch tb3_nav nav.launch.py rviz:=true  (터미널 2)
실물:  Pi 에서 turtlebot3 bringup, 노트북에서 ros2 launch tb3_nav nav.launch.py use_sim_time:=false

Step 1 의 slam.launch.py 는 '지도를 그리면서' 위치를 잡았고(slam_toolbox), 여기서는 '그려 둔 지도'를
map_server 로 불러와 AMCL(라이다 스캔을 지도에 맞춰 보는 파티클 필터)로 위치를 잡는다.
AMCL 초기 위치는 nav2_params.yaml 에서 (0,0,0) = 출발점으로 정해 두었다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    home = get_package_share_directory('tb3_home')
    bringup = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(home, 'maps', 'home-01.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(home, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup_launch.py')),
            launch_arguments={'use_sim_time': use_sim_time,
                              'map': LaunchConfiguration('map'),
                              'params_file': LaunchConfiguration('params_file'),
                              'slam': 'False',
                              'autostart': 'true'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'rviz_launch.py')),
            condition=IfCondition(LaunchConfiguration('rviz')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),
    ])

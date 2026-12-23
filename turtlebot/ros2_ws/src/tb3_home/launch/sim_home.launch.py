"""Gazebo에 home_01 월드를 띄우고 TurtleBot3 Waffle을 (0,0)에 스폰한다.

    ros2 launch tb3_home sim_home.launch.py            # Gazebo 창 포함
    ros2 launch tb3_home sim_home.launch.py gui:=false # 서버만 (가볍게)

TURTLEBOT3_MODEL 환경변수(waffle)를 turtlebot3_gazebo 쪽 launch가 읽는다.
"""
import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 실물 카메라(OV5647, Pi 에서 640x480 약 5fps 전송, 화각 약 54°)에 시뮬 카메라를 맞춘다.
# TurtleBot3 waffle 기본 카메라는 1920x1080 30fps 화각 59° → 비전 결과와 gzserver 부하가 실물과 달라짐
CAMERA = {'width': 640, 'height': 480, 'horizontal_fov': 0.942, 'update_rate': 10}


def pi_camera_sdf(src, tray=None):
    """waffle model.sdf 의 camera 센서 값만 바꾼 사본 경로 (원본 패키지는 건드리지 않음)."""
    s = open(src).read()
    i = s.index('<sensor name="camera"')
    j = s.index('</sensor>', i)
    cam = s[i:j]
    for tag, val in CAMERA.items():
        cam = re.sub(rf'<{tag}>[^<]*</{tag}>', f'<{tag}>{val}</{tag}>', cam, count=1)
    sdf = s[:i] + cam + s[j:]
    if tray:
        from tb3_home.tray import mount
        sdf = mount(sdf, tray)
    with tempfile.NamedTemporaryFile(mode='w', suffix='.sdf', delete=False) as f:
        f.write(sdf)
    return f.name


def generate_launch_description():
    pkg_home = get_package_share_directory('tb3_home')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch = os.path.join(tb3_gazebo, 'launch')
    model = os.environ.get('TURTLEBOT3_MODEL', 'waffle')
    tray = os.path.join(pkg_home, 'models', 'tray') if os.getenv('DEMO_TRAY') == '1' else None
    robot_sdf = pi_camera_sdf(os.path.join(tb3_gazebo, 'models', f'turtlebot3_{model}', 'model.sdf'), tray)
    # 마네킹 등 우리 모델(model://mannequin_175)을 Gazebo 가 찾도록
    model_path = os.path.join(pkg_home, 'models') + ':' + os.environ.get('GAZEBO_MODEL_PATH', '')

    world = os.path.join(pkg_home, 'worlds', 'home_01.world')
    gui = LaunchConfiguration('gui')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        *([Node(package='tb3_home', executable='tray_scan', output='screen',
                parameters=[{'use_sim_time': use_sim_time}])] if tray else []),
        # 실물과 같은 모델로 고정 (셸에서 깜빡해도 안전하게)
        SetEnvironmentVariable('TURTLEBOT3_MODEL', model),
        # 온라인 모델 DB 조회 끄기 (WSL 등에서 시작이 수십 초~무한 대기하는 원인)
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='0.0'),

        # 물리 시뮬레이션 서버 (/clock 발행 → use_sim_time 기준 시계)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),
        # 3D 화면 (선택)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(gui)),
        # URDF → /tf_static (base_footprint → base_scan 등 센서 위치)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items()),
        # 로봇 스폰 (Gazebo 플러그인이 /scan, /odom, /tf(odom→base_footprint), /cmd_vel 을 제공)
        # turtlebot3 기본 spawn launch 는 /spawn_entity 를 30초만 기다리는데, gzserver 가 늦게 뜨면
        # (WSL·디스크 캐시 상태에 따라 30초 넘게 걸리기도 함) 로봇 없이 시뮬이 도는 일이 있어 120초로 늘림
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', model, '-file', robot_sdf, '-timeout', '120',
                        '-x', LaunchConfiguration('x_pose'), '-y', LaunchConfiguration('y_pose'), '-z', '0.01']),
    ])

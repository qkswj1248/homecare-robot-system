"""Pi4 주변장치 입출력 노드(음성 재생 + 녹화 LED) 동시 실행 런치 파일.

    ros2 launch tb3_pi pi_io.launch.py                 # 실물 기본값 (backend:=real → aplay + gpiod)
    ros2 launch tb3_pi pi_io.launch.py backend:=log    # 시뮬·노트북용 (실제 재생·GPIO 없이 로그만)
"""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    cfg = os.path.join(get_package_share_directory('tb3_pi'), 'config', 'pi_io.yaml')
    backend = LaunchConfiguration('backend').perform(context).strip()
    speech_over = {'player': 'log'} if backend == 'log' else {}
    led_over = {'backend': 'log'} if backend == 'log' else {}
    return [
        Node(
            package='tb3_pi',
            executable='speech_node',
            name='tb3_speech',
            output='screen',
            parameters=[cfg] + ([speech_over] if speech_over else []),
        ),
        Node(
            package='tb3_pi',
            executable='led_node',
            name='tb3_led',
            output='screen',
            parameters=[cfg] + ([led_over] if led_over else []),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='real', description='real(실물 aplay/gpiod) 또는 log(시뮬)'),
        OpaqueFunction(function=_nodes),
    ])

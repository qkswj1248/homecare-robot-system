"""비전 노드 실행.

    ros2 launch tb3_vision vision.launch.py                                   # Gazebo 카메라
    ros2 launch tb3_vision vision.launch.py image_topic:=/camera/image_raw/compressed compressed:=true
    ros2 launch tb3_vision vision.launch.py model:=~/tb3_models/yolo26x-pose.pt record_path:=~/tb3_records/a.mp4
인자를 주지 않으면 config/vision.yaml 값을 쓴다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDABLE = ['image_topic', 'compressed', 'model', 'imgsz', 'rotate', 'record_path', 'max_fps', 'sim_dark_gain', 'camera_hfov']


def _node(context):
    cfg = os.path.join(get_package_share_directory('tb3_vision'), 'config', 'vision.yaml')
    over = {'use_sim_time': LaunchConfiguration('use_sim_time').perform(context) == 'true'}
    for k in OVERRIDABLE:
        v = LaunchConfiguration(k).perform(context)
        if v != '':
            num = {'imgsz': int, 'max_fps': float, 'sim_dark_gain': float, 'camera_hfov': float}.get(k, str)
            over[k] = {'true': True, 'false': False}.get(v) if v in ('true', 'false') else num(v)
    return [Node(package='tb3_vision', executable='vision_node', name='tb3_vision', output='screen',
                 parameters=[cfg, over])]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument('use_sim_time', default_value='true')] +
        [DeclareLaunchArgument(k, default_value='') for k in OVERRIDABLE] +
        [OpaqueFunction(function=_node)])

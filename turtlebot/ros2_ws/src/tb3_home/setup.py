from glob import glob

from setuptools import setup

package_name = 'tb3_home'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/models/mannequin_175', glob('models/mannequin_175/model.*')),
        ('share/' + package_name + '/models/mannequin_175/meshes', glob('models/mannequin_175/meshes/*.stl')),
        # 맵 파일은 저장 후 colcon build 를 다시 해야 share 에 반영된다
        ('share/' + package_name + '/models/tray', glob('models/tray/*.stl')),
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm') + glob('maps/*.png')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='turtlebot',
    maintainer_email='turtlebot@example.com',
    description='home-01 Gazebo world, SLAM map, room zones',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'tray_scan = tb3_home.tray:main',
            'explore_waypoints = tb3_home.explore_waypoints:main',
            'annotate_map = tb3_home.annotate_map:main',
        ],
    },
)

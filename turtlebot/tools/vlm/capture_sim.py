"""Gazebo 마네킹 장면을 로봇 카메라(/camera/image_raw)로 찍어 VLM 스모크 시험용 사진을 만든다 (글자·박스 없는 원본).

    (시뮬 먼저: ros2 launch tb3_home sim_home.launch.py gui:=false)
    python3 tools/vlm/capture_sim.py [출력 폴더=~/tb3_sim_out/vlm_smoke]
로봇은 출발점 (0,0) 에서 +x 를 본다고 가정. 파일 이름에 정답(lying/stand/empty)을 넣어 smoke.py 가 채점한다.
"""
import os
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

SCENES = [   # 이름, pose, x, y, yaw, z
    ('sim_lying_side_50cm', 'lying_side', 0.50, 0.00, 1.5708, 0.0),
    ('sim_lying_side_70cm', 'lying_side', 0.70, 0.00, 1.5708, 0.0),
    ('sim_lying_back_60cm', 'lying_back', 0.60, 0.00, 1.5708, 0.0),
    ('sim_lying_front_60cm', 'lying_front', 0.60, 0.05, -1.5708, 0.0),
    ('sim_lying_head_end_60cm', 'lying_side', 0.60, 0.00, 3.1416, 0.0),
    ('sim_lying_feet_end_60cm', 'lying_side', 0.60, 0.00, 0.0, 0.0),
    ('sim_lying_diag_60cm', 'lying_back', 0.60, 0.05, 0.785, 0.0),
    ('sim_stand_50cm', 'standing', 0.50, 0.00, 3.1416, 0.0),
    ('sim_stand_70cm', 'standing', 0.70, 0.10, 3.1416, 0.0),
    ('sim_empty', None, 0, 0, 0, 0),
]


def delete():
    subprocess.run(['ros2', 'service', 'call', '/delete_entity', 'gazebo_msgs/srv/DeleteEntity', '{name: figure}'],
                   capture_output=True, timeout=20)


def spawn(pose, x, y, yaw, z):
    subprocess.run(['ros2', 'launch', 'tb3_home', 'spawn_figure.launch.py', f'pose:={pose}', f'x:={x}', f'y:={y}',
                    f'yaw:={yaw}', f'z:={z}'], capture_output=True, timeout=60)


def main():
    out = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/tb3_sim_out/vlm_smoke')
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('vlm_capture')
    box = {}
    node.create_subscription(Image, '/camera/image_raw', lambda m: box.__setitem__('m', (m, time.time())),
                             qos_profile_sensor_data)
    for name, pose, x, y, yaw, z in SCENES:
        delete()
        if pose:
            spawn(pose, x, y, yaw, z)
        t0 = time.time()
        while time.time() - t0 < 2.5 or 'm' not in box or box['m'][1] < t0 + 2.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - t0 > 20:
                break
        m = box['m'][0]
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        img = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a
        p = os.path.join(out, name + '.jpg')
        cv2.imwrite(p, img)
        print(p, flush=True)
    delete()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

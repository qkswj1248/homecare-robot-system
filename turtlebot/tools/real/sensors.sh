#!/bin/bash
# 부착 센서·장치 연동 확인 (sim2real 1단계). Pi 쪽 bringup·카메라·tb3_pi 를 먼저 띄운다.
#   bash tools/real/sensors.sh                      # 스피커 → LED → 라이다 방향 → 카메라 한 장 + HOME 마커 → 카메라 실측값 입력
#   bash tools/real/sensors.sh --only camera        # 일부만 (speaker,led,lidar,camera,measure)
#   CAM_TOPIC=/camera/image_raw bash tools/real/sensors.sh
# 실측값은 ~/tb3_demo/real_measure.yaml 에 저장되고 up.sh 가 자동으로 덮어 쓴다.
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
python3 $HERE/sensors_check.py --cam ${CAM_TOPIC:-/camera/image_raw/compressed} "$@"

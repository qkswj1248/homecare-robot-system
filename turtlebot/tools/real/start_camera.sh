#!/bin/bash
# Pi 에서 돌리는 카메라 노드 (Pi 의 ~/start_camera.sh 와 같은 내용. 바꾸면 scp 로 다시 복사)
# 640x480, 5fps, JPEG 품질 80. 기본 30fps 그대로면 약 25Mbps 라 Wi-Fi 가 막혀 /scan 까지 끊김 (12/21 실측)
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=15
v4l2-ctl -d /dev/video0 --set-parm=${FPS:-5}      # v4l2_camera 는 fps 파라미터를 무시해서 장치에서 제한
# 압축 품질 파라미터는 이름이 점으로 시작해 -p 로는 못 넣음 → 파일로
cat > /tmp/camera_params.yaml <<Y
/camera/v4l2_camera:
  ros__parameters:
    video_device: /dev/video0
    image_size: [640, 480]
    camera_frame_id: camera_rgb_optical_frame
    ".image_raw.jpeg_quality": ${QUALITY:-80}
Y
exec ros2 run v4l2_camera v4l2_camera_node --ros-args -r __ns:=/camera --params-file /tmp/camera_params.yaml

#!/bin/bash
# 실물 주행 기록·재생. 기록은 노트북에서 (Pi SD 카드는 느리고 작음).
#
#   bash tools/real/bag.sh record [이름]       # ~/tb3_bags/<날짜시각>_<이름> 에 기록, Ctrl+C 로 끝
#   bash tools/real/bag.sh list                # 기록 목록과 길이
#   bash tools/real/bag.sh play <bag> [옵션]    # 그대로 재생 (--clock 포함). 옵션은 ros2 bag play 로 넘김 (-r 0.5 등)
#   bash tools/real/bag.sh vision <bag>        # 카메라만 재생하고 비전 노드를 다시 돌림 → 판정 화면으로 확인
#                                              #   vision.yaml·모델을 바꿔 가며 같은 장면을 반복 재현할 때
#   bash tools/real/bag.sh rviz <bag>          # 전부 재생 + RViz 디버그 화면 (그때 로봇이 본 것 그대로)
#
# 재생은 로봇과 섞이지 않게 기본으로 다른 ROS_DOMAIN_ID(BAG_DOMAIN, 기본 99)에서 한다.
# 기록에는 raw 영상을 넣지 않는다 (CAM_TOPIC 압축 영상만).
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash 2>/dev/null
DIR=${TB3_BAGS:-$HOME/tb3_bags}; mkdir -p $DIR
CAM_TOPIC=${CAM_TOPIC:-/camera/image_raw/compressed}
TOPICS="/scan /odom /imu /joint_states /battery_state /tf /tf_static /robot_description /cmd_vel
 $CAM_TOPIC /camera/camera_info
 /map /amcl_pose /particle_cloud /initialpose /plan /local_plan /goal_pose
 /navigate_to_pose/_action/status /navigate_to_pose/_action/feedback
 /person_observation /vision/annotated/compressed /vision/capture/compressed /virtual_obstacles
 /tb3/speech /tb3/light /tb3/rec_led /rosout"

bag_path() { [ -d "$1" ] && echo "$1" || echo "$DIR/$1"; }
need_bag() { [ -n "$1" ] && [ -d "$(bag_path $1)" ] || { echo "bag 없음: $1  (bash $0 list)"; exit 1; }; }
replay_env() { export ROS_DOMAIN_ID=${BAG_DOMAIN:-99}; echo "재생 도메인 ROS_DOMAIN_ID=$ROS_DOMAIN_ID (로봇과 분리)"; }

case "$1" in
  record)
    out=$DIR/$(date +%m%d_%H%M%S)${2:+_$2}
    echo "기록: $out  (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, Ctrl+C 로 끝)"
    # 아직 없는 토픽도 생기면 잡히도록 목록으로 지정. /map 은 transient_local 이라 기록 시작 전에 떠 있어도 들어감
    ros2 bag record -o $out --include-hidden-topics $TOPICS
    ;;
  list)
    for b in $(ls -d $DIR/*/ 2>/dev/null); do
      d=$(ros2 bag info $b 2>/dev/null | grep -oP 'Duration:\s*\K\S+'); s=$(du -sh $b | cut -f1)
      printf "%-32s %8s %6s\n" "$(basename $b)" "${d:-?}" "$s"
    done ;;
  play)
    need_bag "$2"; replay_env; b=$(bag_path $2); shift 2
    ros2 bag play $b --clock "$@" ;;
  vision)
    need_bag "$2"; replay_env; b=$(bag_path $2)
    cam=$(ros2 bag info $b | grep -oP 'Topic:\s*\K\S*camera\S*compressed' | head -1); cam=${cam:-$CAM_TOPIC}
    echo "카메라 $cam 만 재생 → 새 비전 노드 결과: /vision/annotated/compressed (rqt_image_view)"
    ros2 launch tb3_vision vision.launch.py use_sim_time:=true image_topic:=$cam compressed:=true & V=$!
    ros2 run rqt_image_view rqt_image_view /vision/annotated/compressed >/dev/null 2>&1 & R=$!
    trap 'kill $V $R 2>/dev/null' EXIT
    sleep 8   # YOLO 모델 로드
    ros2 bag play $b --clock --topics $cam /tf /tf_static ;;
  rviz)
    need_bag "$2"; replay_env; b=$(bag_path $2)
    rviz2 -d $HERE/debug.rviz --ros-args -p use_sim_time:=true >/dev/null 2>&1 & R=$!
    trap 'kill $R 2>/dev/null' EXIT
    sleep 3; ros2 bag play $b --clock ;;
  *) sed -n '2,13p' "$0" ;;
esac

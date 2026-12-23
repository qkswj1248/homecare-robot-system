#!/bin/bash
# 실물 지도 제작 (sim2real 2단계). Pi 에서 turtlebot3 bringup 이 떠 있어야 한다.
#
#   bash tools/real/map.sh start            # SLAM(slam_toolbox, use_sim_time false) + RViz + 키보드 운전 창 (TELEOP=false 면 창 없이)
#   bash tools/real/map.sh teleop           # 이 터미널에서 키보드 운전 (w/x 전후, a/d 회전, s 정지). 천천히 한 바퀴
#   bash tools/real/map.sh mark living|bedroom|med   # 로봇이 서 있는 자리를 방 도착점·복약 배달 자리로 기록. med = 사람(마네킹)이 서 있을 자리 (로봇은 0.7m 앞에 섬). 약은 HOME 에서 실음
#   bash tools/real/map.sh marker           # HOME 마커를 어디로 잡고 있는지 보기
#   bash tools/real/map.sh save <이름>       # ~/maps/<이름>.yaml/.pgm 저장 + 방 구역 파일 틀 + up.sh 기본 지도로 지정
#   bash tools/real/map.sh points           # RViz 'Publish Point' 로 찍은 좌표를 [x, y] 로 출력 (방 모서리·HOME 앞·복약 자리)
#   bash tools/real/map.sh stop             # SLAM·RViz 끄기
#   bash tools/real/map.sh use <이름>        # 저장해 둔 다른 지도를 up.sh 기본으로
#
# save 뒤 할 일: ~/maps/<이름>_rooms.yaml 을 points 로 찍은 값으로 고친다 (rooms, room_goals, dock.front, med_spot, lying_allowed_zones)
# up.sh 는 ~/maps/current.yaml 이 있으면 그 지도를, ~/tb3_demo/real_map.yaml 로 rooms_file 을 쓴다 (map_id 는 서버와 맞춘 값 유지).
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export TB3_SIM_OUT=${TB3_REAL_OUT:-$HOME/tb3_real_out}; L=$TB3_SIM_OUT/ros_logs; mkdir -p $L
B="bash $REPO/tools/sim/bg.sh"
MAPS=${TB3_MAPS:-$HOME/maps}; mkdir -p $MAPS
TEMPLATE=$REPO/ros2_ws/src/tb3_home/maps/home-01_rooms.yaml

use_map() {  # 이름 → current.yaml 링크 + real_map.yaml
  [ -f $MAPS/$1.yaml ] || { echo "지도 없음: $MAPS/$1.yaml"; exit 1; }
  ln -sfn $1.yaml $MAPS/current.yaml
  mkdir -p $HOME/tb3_demo
  # map_id 는 서버(관제)와 맞춘 값이라 그대로 둔다 (robot.yaml home-01). 바꿔야 하면 MAP_ID=... 로
  { printf '# tools/real/map.sh 가 씀. up.sh 가 robot.yaml 위에 덮어씀\ntb3_robot:\n  ros__parameters:\n    rooms_file: %s\n' "$MAPS/$1_rooms.yaml"
    [ -n "$MAP_ID" ] && printf '    map_id: %s\n' "$MAP_ID"; } > $HOME/tb3_demo/real_map.yaml
  echo "up.sh 기본 지도: $MAPS/current.yaml → $1.yaml, 방 구역: $MAPS/$1_rooms.yaml"
}

case "$1" in
  start)
    for n in slam scanfix marker rviz; do [ -f $L/$n.pid ] && $B stop $n >/dev/null 2>&1; done
    $B start scanfix python3 $HERE/scan_fix.py      # 점 개수가 바뀌는 스캔을 slam_toolbox 가 버리지 않게
    $B start slam ros2 launch tb3_home slam.launch.py use_sim_time:=${USE_SIM_TIME:-false} scan_topic:=/scan_fixed
    rm -f $TB3_SIM_OUT/marker.json; $B start marker python3 -u $HERE/marker_map.py watch   # HOME 마커 위치를 지도 좌표로 모음
    sleep 3; [ "${RVIZ:-true}" = true ] && $B start rviz rviz2 -d $HERE/debug.rviz
    if [ "${TELEOP:-true}" = true ]; then       # 운전 창. 이미 있으면 새로 안 띄움 (두 창이 동시에 바퀴 명령을 내지 않게)
      if pgrep -f "[t]eleop_keyboard|[t]eleop_window.sh" >/dev/null; then echo "운전 창이 이미 떠 있어 그대로 씁니다"
      elif [ -n "$DISPLAY" ] && command -v gnome-terminal >/dev/null; then
        gnome-terminal --title="터틀봇 운전" --geometry=80x32 -- bash $HERE/teleop_window.sh 2>/dev/null
      else echo "창을 띄울 수 없음 → 다른 터미널에서: bash $0 teleop"; fi
    fi
    echo "SLAM 시작. 운전 창에서 Enter 를 누르고 운전하세요 (끝나면 bash $0 save <이름>)"
    echo "요령: 0.1m/s 이하로 천천히, 같은 자리를 한 번 더 지나 루프를 닫기, 유리·거울은 테이프로 가리기" ;;
  teleop)
    export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-waffle_pi}
    ros2 run turtlebot3_teleop teleop_keyboard ;;
  mark) python3 $HERE/marker_map.py mark "$2" ;;
  marker) tail -n 5 -f $L/marker.log ;;
  save)
    [ -n "$2" ] || { echo "이름을 주세요: bash $0 save real-home"; exit 1; }
    ros2 run nav2_map_server map_saver_cli -f $MAPS/$2 --ros-args -p save_map_timeout:=10.0 || exit 1
    if [ ! -f $MAPS/$2_rooms.yaml ]; then
      { echo "# $2 방 구역 (map 좌표계, m). home-01 값으로 채운 틀: bash tools/real/map.sh points 로 찍어 전부 바꿀 것"
        cat $TEMPLATE; } > $MAPS/$2_rooms.yaml
      echo "방 구역 틀: $MAPS/$2_rooms.yaml  ← 아직 시뮬 값이니 반드시 고치기"
    fi
    python3 $HERE/marker_map.py apply $MAPS/$2_rooms.yaml
    use_map $2 ;;
  use) use_map "$2" ;;
  points)
    echo "RViz 위쪽 'Publish Point' 를 누르고 지도 위를 클릭하세요. Ctrl+C 로 끝."
    python3 -u - <<'PY'
import rclpy
from geometry_msgs.msg import PointStamped
rclpy.init(); n = rclpy.create_node('tb3_points')
n.create_subscription(PointStamped, '/clicked_point', lambda m: print(f'[{m.point.x:.2f}, {m.point.y:.2f}]', flush=True), 10)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
PY
    ;;
  stop) for n in slam scanfix marker rviz; do [ -f $L/$n.pid ] && $B stop $n >/dev/null 2>&1; done; echo "SLAM 정지" ;;
  *) sed -n '2,16p' "$0" ;;
esac

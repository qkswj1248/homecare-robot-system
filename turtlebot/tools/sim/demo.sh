#!/bin/bash
# Step 5 시연 (WSL, 화면 있음). Gazebo + RViz + 로봇 카메라 판정 화면을 띄우고 장면을 하나씩 건다.
#
#   bash tools/sim/demo.sh up              # 전부 띄우기 (Gazebo GUI, RViz, 판정 화면, NAV2, 비전, Mock 서버, MediaMTX, 로봇)
#                                          #   DEMO_GUI=false 면 화면 없이 (리허설 확인용)
#   bash tools/sim/demo.sh scenario [1,2B,2A]  # 데모 1·2 자동 진행 + 자막 (step/demo_scenario.md)
#   bash tools/sim/demo.sh watch           # 응급 영상 보기 (MediaMTX 경로를 ffplay 대신 브라우저로: 주소 출력)
#   bash tools/sim/demo.sh side            # 침실 바닥에 옆으로 누운 마네킹 → 다가가 관찰 → 10초 → 신고 (경로 B)
#   bash tools/sim/demo.sh headon          # 거실에 머리가 로봇 쪽인 마네킹 → 정면에선 안 보임 → 다시 보기 → 신고 (능동 인지)
#   bash tools/sim/demo.sh bed             # 침대 위 누움 → 신고 안 함
#   bash tools/sim/demo.sh mmwave 1.5 0.0  # 관제 데모 버튼 (경로 A)
#   bash tools/sim/demo.sh end             # 관제에서 응급 해제 (end_emergency)
#   bash tools/sim/demo.sh clear           # 마네킹 치우기
#   bash tools/sim/demo.sh log             # 로봇 판단 로그 따라 보기 (Ctrl+C 로 빠져나옴)
#   bash tools/sim/demo.sh down            # 전부 끄기
# 로그: $TB3_SIM_OUT/ros_logs (기본 ~/tb3_sim_out). up 은 시작 전에 killgz 로 ROS/Gazebo 를 모두 정리한다.
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ROS 2 가 없는 셸입니다 (Git Bash?). WSL 터미널에서 실행하세요:"
  echo "  wsl -d Ubuntu-22.04"
  echo "  cd /mnt/c/work/SSAFY_FINAL && bash tools/sim/demo.sh ${1:-up}"
  exit 1
fi
HERE=$(cd "$(dirname "$0")" && pwd)
export TB3_SIM_OUT=${TB3_SIM_OUT:-$HOME/tb3_sim_out}; S=$TB3_SIM_OUT; mkdir -p $S
B="bash $HERE/bg.sh"
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export TURTLEBOT3_MODEL=waffle
MOCK=http://127.0.0.1:8080

figure() {   # pose x y yaw [z]
  ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: figure}" >/dev/null 2>&1
  ros2 launch tb3_home spawn_figure.launch.py pose:=$1 x:=$2 y:=$3 yaw:=$4 z:=${5:-0.0} 2>&1 | grep -oE "Successfully spawned|Spawn service failed.*" | head -1
}

case "$1" in
  up)
    export DEMO_TRAY=${DEMO_TRAY:-1}
    bash $HERE/../killgz.sh | tail -1
    (cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -1)
    G=${DEMO_GUI:-true}
    # event_ids.json 은 지우지 않는다: 번호가 계속 올라가야 관제(Mock)에 남은 예전 사고와 안 겹침
    rm -f $S/ros_logs/{sim,nav,vision,mock,robot,pi,view,mtx}.log ~/.tb3/outbox.db*
    $B start sim ros2 launch tb3_home sim_home.launch.py gui:=$G
    for i in $(seq 1 70); do grep -qE "Spawn status|Spawn service failed" $S/ros_logs/sim.log 2>/dev/null && break; sleep 2; done
    sleep 3
    $B start nav ros2 launch tb3_nav nav.launch.py rviz:=$G
    for i in $(seq 1 30); do [ "$(grep -c 'Managed nodes are active' $S/ros_logs/nav.log)" -ge 2 ] && break; sleep 2; done
    ros2 launch tb3_home spawn_figure.launch.py pose:=standing x:=5 y:=5 name:=warm >/dev/null 2>&1   # 메시 미리 로드
    ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: warm}" >/dev/null 2>&1
    $B start vision ros2 launch tb3_vision vision.launch.py
    for i in $(seq 1 60); do grep -q "person_observation" $S/ros_logs/vision.log 2>/dev/null && break; sleep 2; done
    [ "$G" = true ] && $B start view ros2 run rqt_image_view rqt_image_view /vision/annotated/compressed
    [ -x $HOME/tb3_tools/mediamtx ] && $B start mtx $HOME/tb3_tools/mediamtx $HOME/tb3_tools/mediamtx.yml
    $B start mock python3 -u $HERE/../../mock_server/mock_server.py --quiet 30
    sleep 1
    # sim_overrides: 해제한 자리 무시 60초 (기본 1800초면 같은 자리 재촬영이 30분 동안 안 됨)
    # DEMO_IDLE=dock: 평소 독 대기 운영 (sim_overrides_dock.yaml 이 idle_behavior 를 덮어씀)
    OV=$HERE/sim_overrides.yaml
    [ "${DEMO_IDLE:-patrol}" = dock ] && OV=$HERE/sim_overrides_dock.yaml
    $B start robot ros2 launch tb3_core robot.launch.py extra_params:=$OV
    $B start pi ros2 launch tb3_pi pi_io.launch.py backend:=log
    echo "준비 완료: Gazebo · RViz · 판정 화면(rqt_image_view) · MediaMTX. 로봇이 거실↔침실 순찰을 시작합니다."
    ;;
  scenario) python3 -u $HERE/demo_scenario.py ${2:-1,2B,2A} ;;
  watch)  sid=$(curl -s http://127.0.0.1:9997/v3/paths/list | python3 -c "import sys,json; i=[p['name'] for p in json.load(sys.stdin)['items'] if p.get('ready')]; print(i[-1] if i else '')")
          [ -n "$sid" ] && echo "윈도우 브라우저에서 열기: http://localhost:8889/$sid" || echo "송출 중인 영상 없음 (응급 중에만)" ;;
  side)   figure lying_side 1.85 -0.45 3.1416 ;;
  headon) figure lying_side -0.75 0.0 0.0 ;;
  bed)    figure lying_side 1.775 0.70 1.5708 0.15 ;;
  clear)  ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: figure}" >/dev/null 2>&1; echo "치움" ;;
  mmwave) curl -s -X POST $MOCK/mock/command -d "{\"command\":\"simulate_mmwave\",\"parameters\":{\"x\":${2:-1.5},\"y\":${3:-0.0}},\"ttl\":30}"; echo ;;
  end)    curl -s -X POST $MOCK/mock/command -d '{"command":"end_emergency","event_id":"current","ttl":30}'; echo ;;
  log)    tail -n 30 -f $S/ros_logs/robot.log | grep --line-buffered -E "경로|정책|응급|명령|순찰" | sed -u 's/.*\[tb3_robot\]: //' ;;
  down)   for n in pi robot mock mtx view vision nav sim; do $B stop $n >/dev/null 2>&1; done; bash $HERE/../killgz.sh | tail -1 ;;
  *)      sed -n '2,15p' "$0" ;;
esac

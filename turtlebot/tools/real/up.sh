#!/bin/bash
# 실물 TurtleBot3 시연 (노트북 쪽). Pi 에서 bringup·카메라·tb3_pi 가 먼저 떠 있어야 한다.
#
#   bash tools/real/up.sh up        # 점검(preflight) → NAV2 → 비전 → MediaMTX → 로봇 노드 (+ RViz 디버그 화면)
#   bash tools/real/up.sh status    # 띄운 프로세스와 로그 끝줄
#   bash tools/real/up.sh log [이름] # 로그 따라 보기 (기본 robot). 이름: nav vision mtx robot rviz
#   bash tools/real/up.sh rviz      # RViz 디버그 화면만 다시 띄우기
#   bash tools/real/up.sh down      # 노트북 쪽 전부 끄기 (Pi 는 건드리지 않음)
#
# 환경 변수 (기본값)
#   MAP=~/maps/current.yaml (map.sh save 가 만듦. 없으면 시뮬 home-01.yaml)
#   CAM_TOPIC=/camera/image_raw/compressed
#   VLM=0 (1 이면 애매할 때 VLM 에 묻기: 서버를 띄우고 tools/vlm/vlm_on.yaml 을 더함. down 은 VLM 서버도 끔)
#   VISION_IMGSZ=960 (YOLO 입력 크기, 12/21 실물 비교로 정함)  VISION_MODEL= (빈 값 = vision.yaml 의 yolo26m-pose)
#   RVIZ=true  SKIP_PREFLIGHT=0  STRICT=0 (1 이면 점검 FAIL 시 띄우지 않음)
#   덮어쓰기 순서 (있는 것만): real_overrides.yaml → ~/tb3_demo/real_measure.yaml(sensors.sh 카메라 실측)
#                              → ~/tb3_demo/real_map.yaml(map.sh: rooms_file) → DEMO_YAML=~/tb3_demo/robot_demo.yaml
# 로그: $TB3_REAL_OUT/ros_logs (기본 ~/tb3_real_out)
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash
export TB3_SIM_OUT=${TB3_REAL_OUT:-$HOME/tb3_real_out}; L=$TB3_SIM_OUT/ros_logs; mkdir -p $L   # bg.sh 가 이 경로에 로그·pid
B="bash $REPO/tools/sim/bg.sh"
if [ -z "$MAP" ]; then
  MAP=$HOME/maps/current.yaml; [ -f $MAP ] || MAP=$(ros2 pkg prefix tb3_home)/share/tb3_home/maps/home-01.yaml
fi
CAM_TOPIC=${CAM_TOPIC:-/camera/image_raw/compressed}
DEMO_YAML=${DEMO_YAML:-$HOME/tb3_demo/robot_demo.yaml}
NAMES="robot mtx vision nav rviz"

rviz_up() { $B start rviz rviz2 -d $HERE/debug.rviz; }

case "$1" in
  up)
    if [ "${SKIP_PREFLIGHT:-0}" != 1 ]; then
      bash $HERE/preflight.sh || { [ "${STRICT:-0}" = 1 ] && { echo "STRICT=1: 점검 실패로 중단"; exit 1; }
                                   echo "점검 FAIL 이 있지만 계속 띄웁니다 (멈추려면 STRICT=1)"; }
    fi
    for n in $NAMES; do [ -f $L/$n.pid ] && $B stop $n >/dev/null 2>&1; done
    rm -f $L/{nav,vision,mtx,robot,rviz}.log
    echo "지도: $MAP"
    $B start nav ros2 launch tb3_nav nav.launch.py use_sim_time:=false map:=$MAP
    for i in $(seq 1 30); do [ "$(grep -c 'Managed nodes are active' $L/nav.log 2>/dev/null)" -ge 2 ] && break; sleep 2; done
    grep -q 'Managed nodes are active' $L/nav.log || echo "경고: NAV2 가 60초 안에 active 가 안 됨 → up.sh log nav"
    HFOV=$(cat $HERE/real_overrides.yaml $HOME/tb3_demo/real_measure.yaml 2>/dev/null | sed -n 's/^ *camera_hfov: *\([0-9.]*\).*/\1/p' | tail -1)
    $B start vision ros2 launch tb3_vision vision.launch.py use_sim_time:=false image_topic:=$CAM_TOPIC compressed:=true imgsz:=${VISION_IMGSZ:-960} ${VISION_MODEL:+model:=$VISION_MODEL} ${HFOV:+camera_hfov:=$HFOV}
    [ -x $HOME/tb3_tools/mediamtx ] && $B start mtx $HOME/tb3_tools/mediamtx $HOME/tb3_tools/mediamtx.yml
    EXTRA=$HERE/real_overrides.yaml
    for f in $HOME/tb3_demo/real_measure.yaml $HOME/tb3_demo/real_map.yaml; do [ -f $f ] && EXTRA=$EXTRA,$f; done
    [ -f $HOME/tb3_demo/real_map.yaml ] || echo "참고: 실물 지도 설정 없음 → 시뮬 home-01 방 구역 사용 (bash tools/real/map.sh save)"
    [ -f "$DEMO_YAML" ] && EXTRA=$EXTRA,$DEMO_YAML || echo "참고: $DEMO_YAML 없음 → robot.yaml 의 server_url(Mock 127.0.0.1) 사용"
    if [ "${VLM:-0}" = 1 ]; then
      bash $REPO/tools/vlm/serve.sh start && EXTRA=$EXTRA,$REPO/tools/vlm/vlm_on.yaml && touch $L/vlm.on || echo "경고: VLM 서버 실패 → 규칙만으로 진행"
    fi
    $B start robot ros2 launch tb3_core robot.launch.py use_sim_time:=false extra_params:=$EXTRA
    [ "${RVIZ:-true}" = true ] && rviz_up
    echo "준비 완료. RViz 에서 '2D Pose Estimate' 로 초기 위치가 맞는지 확인하세요. 로그: bash $0 log"
    ;;
  rviz)   [ -f $L/rviz.pid ] && $B stop rviz >/dev/null 2>&1; rviz_up ;;
  status) for n in $NAMES; do
            p=$L/$n.pid
            if [ -f $p ] && kill -0 $(cat $p) 2>/dev/null; then s=RUN; else s=--; fi
            printf "%-7s %-4s %s\n" $n $s "$(tail -n 1 $L/$n.log 2>/dev/null | cut -c1-110)"
          done ;;
  log)    tail -n 40 -f $L/${2:-robot}.log ;;
  down)   for n in $NAMES; do [ -f $L/$n.pid ] && $B stop $n >/dev/null 2>&1; done
          [ -f $L/vlm.on ] && { bash $REPO/tools/vlm/serve.sh stop; rm -f $L/vlm.on; }
          echo "노트북 쪽 정지 (Pi 는 그대로)" ;;
  *)      sed -n '2,19p' "$0" ;;
esac

#!/bin/bash
# 사용: bash tools/sim/dock_truth.sh  (WSL, 약 10분. 남의 Gazebo 가 없는지 killgz -n 으로 먼저 확인)
# HOME 정차 위치 실측: Gazebo 실제 위치(/odom, gazebo_ros_diff_drive odometry_source 기본 1=WORLD, 스폰 (0,0,0) → map 좌표와 같음)
#   vs AMCL heartbeat 자세 vs ArUco 마커편차
cd /mnt/c/work/SSAFY_FINAL || exit 1
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
L=~/tb3_sim_out/ros_logs/robot.log
bash tools/sim/demo.sh down >/dev/null
DEMO_GUI=false DEMO_IDLE=dock bash tools/sim/demo.sh up | tail -1

truth() {
  echo "--- $1 ---"
  grep -E "HOME 정차" $L | tail -1 | sed 's/.*\[tb3_robot\]: //'
  curl -s http://127.0.0.1:8080/mock/status | python3 -c "import sys,json; print('AMCL pose', json.load(sys.stdin)['last_heartbeat']['pose'])" 2>/dev/null || echo "(heartbeat 조회 실패)"
  timeout 10 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose > /tmp/odom_once.yaml 2>/dev/null
  python3 tools/sim/odom_truth.py /tmp/odom_once.yaml
  sleep 15
  timeout 10 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose > /tmp/odom_once.yaml 2>/dev/null
  echo -n "(15초 뒤) "
  python3 tools/sim/odom_truth.py /tmp/odom_once.yaml
  echo "정차 중 보정 로그 누적: $(grep -c "정차 중 벽 수직" $L)회, 독에서 벗어남: $(grep -c "독에서 벗어남" $L)회"
  grep -E "정차 중 벽 수직" $L | tail -2 | sed "s/.*\[tb3_robot\]: //"
}

for i in $(seq 1 120); do grep -q "HOME 정차" $L 2>/dev/null && break; sleep 2; done
sleep 3
truth "1회차 정차"

for n in 2 3; do
  # 사람 없는 복약 배달 → 360° 탐색 → HOME 재정차
  curl -s -X POST -H 'Content-Type: application/json' -d '{"command":"deliver_medication","ttl":30}' http://127.0.0.1:8080/mock/command >/dev/null
  sleep 10
  for i in $(seq 1 120); do [ "$(grep -c 'HOME 정차' $L)" -ge $n ] && break; sleep 2; done
  sleep 3
  truth "${n}회차 정차"
done

bash tools/sim/demo.sh down >/dev/null
bash tools/killgz.sh -n

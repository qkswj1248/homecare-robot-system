# 가림 비교 실측 (WSL): bash tools/sim/occlusion/occlusion_run.sh [P1,P2,P3,P4]
# sim + NAV2 + vision + Mock + robot(경로 B 끔) → 책장·고정 카메라 배치 → 자리마다 고정 카메라 영상 저장 + 로봇 경로 A
# → 모두 끈 뒤(GPU 비움) occlusion_eval.py 로 고정 카메라 영상 평가. 결과 $TB3_SIM_OUT/occlusion/
# 시작 전 killgz 로 ROS/Gazebo 를 모두 정리하니 띄워 둔 시뮬이 있으면 먼저 확인
HERE=$(cd "$(dirname "$0")" && pwd); SIM=$HERE/..
export TB3_SIM_OUT=${TB3_SIM_OUT:-$HOME/tb3_sim_out}; S=$TB3_SIM_OUT; mkdir -p $S
B="bash $SIM/bg.sh"
bash $SIM/../killgz.sh | tail -1
source /opt/ros/humble/setup.bash; cd ~/ros2_ws && colcon build --symlink-install 2>&1 | tail -1; source install/setup.bash
export TURTLEBOT3_MODEL=waffle
rm -rf $S/occlusion $S/ros_logs/{sim,nav,vision,mock,robot}.log ~/.tb3/event_ids.json ~/.tb3/outbox.db*
$B start sim ros2 launch tb3_home sim_home.launch.py gui:=false
for i in $(seq 1 70); do grep -qE "Spawn status|Spawn service failed" $S/ros_logs/sim.log 2>/dev/null && break; sleep 2; done
sleep 3
$B start nav ros2 launch tb3_nav nav.launch.py
for i in $(seq 1 30); do [ "$(grep -c 'Managed nodes are active' $S/ros_logs/nav.log)" -ge 2 ] && break; sleep 2; done
echo "nav active: $(grep -c 'Managed nodes are active' $S/ros_logs/nav.log)"
ros2 launch tb3_home spawn_figure.launch.py pose:=standing x:=5 y:=5 name:=warm >/dev/null 2>&1
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "{name: warm}" >/dev/null 2>&1
$B start vision ros2 launch tb3_vision vision.launch.py
for i in $(seq 1 60); do grep -q "person_observation" $S/ros_logs/vision.log 2>/dev/null && break; sleep 2; done
$B start mock python3 -u $HERE/../../../mock_server/mock_server.py --quiet 30
sleep 1
$B start robot ros2 launch tb3_core robot.launch.py extra_params:=$HERE/occl_overrides.yaml
python3 -u $HERE/occlusion_test.py $1
$B stop robot >/dev/null; $B stop mock >/dev/null; $B stop vision >/dev/null; $B stop nav >/dev/null; $B stop sim >/dev/null
bash $SIM/../killgz.sh | tail -1
python3 -u $HERE/occlusion_eval.py $S/occlusion

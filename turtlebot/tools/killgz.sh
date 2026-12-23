#!/usr/bin/env bash
# killgz — Gazebo / ROS 2 찌꺼기 정리 (WSL 안에서 실행)
#
# 정리 대상
#   1) ros2 launch / ros2 run 과 그 자식들 (Ctrl+C 와 같은 SIGINT 로 먼저 점잖게)
#   2) gzserver / gzclient (포트 11345 를 잡고 남아 있으면 다음 실행이 "Address already in use" 로 꼬임)
#   3) /opt/ros/humble, ~/ros2_ws/install 에서 실행된 노드 (rviz2, slam_toolbox, nav2, map_server ...)
#   4) ros2 daemon (죽은 노드가 `ros2 node list` 에 계속 보이는 원인)
#   6) 시험용 Mock 서버(mock_server.py)·MediaMTX — ROS 가 아니라서 남으면 다음 실행의 포트(8080·8554)를 잡고
#      예전 이벤트를 쥔 채 남음 → 새 로봇의 event_id 와 겹쳐 409 (12/13 데모 리허설에서 발견)
#   5) Fast DDS 공유메모리 파일 /dev/shm/fastrtps_* (비정상 종료 시 남아 통신이 안 되는 원인)
#
# 사용: killgz       정리
#       killgz -n    무엇이 걸리는지 보기만 (dry run)
set -u
DRY=0; [ "${1:-}" = "-n" ] && DRY=1

PATTERN='gzserver|gzclient|ros2 launch|ros2 run|ros2 action|ros2 topic|ros2 service|/opt/ros/humble/|/ros2_ws/install/|mock_server/mock_server\.py|tb3_tools/mediamtx'

list_pids() {  # 자기 자신과 부모 셸은 제외
    pgrep -f "$PATTERN" | grep -vx -e "$$" -e "$PPID" || true
}
show() {
    local pids; pids=$(list_pids)
    [ -z "$pids" ] && return 1
    ps -o pid=,etime=,args= -p $(echo $pids) 2>/dev/null | cut -c1-120 | sed 's/^/    /'
}

echo "[killgz] 대상 프로세스:"
if ! show; then echo "    (없음)"; fi
shm=$(ls /dev/shm 2>/dev/null | grep -E '^(fastrtps_|sem\.fastrtps_)' || true)
[ -n "$shm" ] && echo "[killgz] DDS 공유메모리 파일 $(echo "$shm" | wc -l)개"
[ $DRY -eq 1 ] && exit 0

# 1) 점잖게: launch 에 SIGINT → 자식 노드들이 순서대로 종료할 기회를 줌
pkill -INT -f 'ros2 launch' 2>/dev/null
for _ in 1 2 3 4 5 6 7 8 9 10; do [ -z "$(list_pids)" ] && break; sleep 0.5; done

# 2) 남은 것 SIGTERM → 3) 그래도 남으면 SIGKILL
for sig in TERM KILL; do
    pids=$(list_pids)
    [ -z "$pids" ] && break
    kill -$sig $pids 2>/dev/null
    for _ in 1 2 3 4 5 6; do [ -z "$(list_pids)" ] && break; sleep 0.5; done
done

# 4) ros2 daemon 은 위에서 죽었을 수 있음. 캐시 초기화를 위해 확실히 정지
ros2_bin=/opt/ros/humble/bin/ros2
[ -x "$ros2_bin" ] && (set +u; source /opt/ros/humble/setup.bash && ros2 daemon stop >/dev/null 2>&1)

# 5) DDS 공유메모리: ROS 프로세스가 하나도 없을 때만 삭제
if [ -z "$(list_pids)" ] && [ -n "$shm" ]; then
    (cd /dev/shm && rm -f fastrtps_* sem.fastrtps_* 2>/dev/null)
fi

# 확인
left=$(list_pids)
port=$(ss -ltn 2>/dev/null | grep -c ':11345 ' || true)
if [ -z "$left" ] && [ "$port" = "0" ]; then
    echo "[killgz] 깨끗함 ✔ (ROS/Gazebo 프로세스 0, 포트 11345 비어 있음)"
    exit 0
fi
echo "[killgz] 아직 남음 ✘"
show || true
[ "$port" != "0" ] && ss -ltn 2>/dev/null | grep ':11345 '
exit 1

#!/bin/bash
# dock_test.py 를 최신 도킹 코드·설정값과 함께 Pi 로 복사해 돌리고, 기록을 logs/dock/ 로 가져온다. 인자는 그대로 넘김 (--go, --undock)
R=$(cd "$(dirname "$0")/../.." && pwd); H=${PI_HOST:-$(cat ~/tb3_demo/pi_host 2>/dev/null)}; O="-o BatchMode=yes -o ConnectTimeout=8"
[ -n "$H" ] || { echo "로봇 주소 없음: ~/tb3_demo/pi_host 에 계정@주소 를 적거나 PI_HOST 로 넘기기"; exit 1; }
W=$R/logs/dock/$(date +%H%M%S); mkdir -p "$W/src"
python3 - "$R" "$W/src/dock_params.json" <<'P' || exit 1
import json, sys, yaml
g = lambda p: yaml.safe_load(open(f'{sys.argv[1]}/{p}'))['tb3_robot']['ros__parameters']
d = {**g('ros2_ws/src/tb3_core/config/robot.yaml'), **g('tools/real/real_overrides.yaml')}
json.dump({k: v for k, v in d.items() if k.startswith(('dock_', 'camera_')) and not isinstance(v, str)}, open(sys.argv[2], 'w'))
P
C=$R/ros2_ws/src/tb3_core/tb3_core; cp $C/dock.py "$W/src/dock_core.py"; cp $C/aruco.py "$W/src/dock_aruco.py"; cp $R/tools/real/dock_test.py "$W/src/"
ssh $O $H 'mkdir -p ~/dock_test; rm -f /tmp/dock_stop' && scp -q $O "$W"/src/* $H:dock_test/ || exit 1
trap 'ssh $O $H "touch /tmp/dock_stop"' INT TERM
ssh $O $H "source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=15; exec python3 -u ~/dock_test/dock_test.py $*" | tee "$W/log.txt"; rc=${PIPESTATUS[0]}
scp -q $O "$H:dock_test/dock_*.jpg" "$H:dock_test/dock_log.json" "$W/" 2>/dev/null; echo "기록: $W"; exit $rc

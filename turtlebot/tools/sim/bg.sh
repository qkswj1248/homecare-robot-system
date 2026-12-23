# 사용: bg.sh start <name> <cmd...> | bg.sh stop <name> | bg.sh stopall
L=${TB3_SIM_OUT:-$HOME/tb3_sim_out}/ros_logs; mkdir -p $L
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash; export TURTLEBOT3_MODEL=waffle
case "$1" in
 start) n=$2; shift 2; setsid nohup "$@" > $L/$n.log 2>&1 < /dev/null & echo $! > $L/$n.pid; echo "started $n pid $(cat $L/$n.pid)";;
 stop) [ -f $L/$2.pid ] && kill -INT -- -$(cat $L/$2.pid) 2>/dev/null; sleep 3; kill -9 -- -$(cat $L/$2.pid) 2>/dev/null; rm -f $L/$2.pid; echo "stopped $2";;
 stopall) for p in $L/*.pid; do [ -e "$p" ] || continue; n=$(basename $p .pid); kill -INT -- -$(cat $p) 2>/dev/null; done; sleep 4; for p in $L/*.pid; do [ -e "$p" ] || continue; kill -9 -- -$(cat $p) 2>/dev/null; rm -f $p; done; echo stopped all;;
esac

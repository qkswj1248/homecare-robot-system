#!/bin/bash
# 실물 시연 전 점검: 하나라도 FAIL 이면 종료 코드 1.
#   bash tools/real/preflight.sh            # 노트북 환경 + ROS(토픽·TF·시계) + 서버
#   SEC=10 bash tools/real/preflight.sh     # 토픽 측정 시간 (기본 5초)
#   PI_HOST=ubuntu@192.168.0.20 bash ...    # 있으면 ssh 로 Pi 의 ROS_DOMAIN_ID·시계도 직접 비교
#   EXPECT_DOMAIN=15  CAM_TOPIC=/camera/image_raw/compressed  SERVER_URL=http://...
HERE=$(cd "$(dirname "$0")" && pwd); REPO=$(cd "$HERE/../.." && pwd)
source /opt/ros/humble/setup.bash; source ~/ros2_ws/install/setup.bash 2>/dev/null
FAILS=0; WARNS=0
c_ok=$'\e[32m'; c_w=$'\e[33m'; c_f=$'\e[31m'; c_0=$'\e[0m'
say() {  # level name msg
  case $1 in OK) c=$c_ok;; WARN) c=$c_w; WARNS=$((WARNS+1));; FAIL) c=$c_f; FAILS=$((FAILS+1));; esac
  printf "%s%-4s%s  %-28s %s\n" "$c" "$1" "$c_0" "$2" "$3"
}

echo "== 노트북 환경"
EXP=${EXPECT_DOMAIN:-15}
[ "${ROS_DOMAIN_ID:-0}" = "$EXP" ] && say OK ROS_DOMAIN_ID "$ROS_DOMAIN_ID" \
  || say FAIL ROS_DOMAIN_ID "지금 '${ROS_DOMAIN_ID:-없음(0)}', 기대 $EXP (Pi 와 같아야 함, ~/.bashrc)"
[ "${ROS_LOCALHOST_ONLY:-0}" = 1 ] && say FAIL ROS_LOCALHOST_ONLY "1 이면 Pi 토픽이 안 보임" || say OK ROS_LOCALHOST_ONLY "${ROS_LOCALHOST_ONLY:-0}"
say OK RMW "${RMW_IMPLEMENTATION:-기본(fastrtps)} (Pi 와 같은지 확인)"
[ -n "$TB3_SERVER_TOKEN" ] && say OK TB3_SERVER_TOKEN "설정됨" || say WARN TB3_SERVER_TOKEN "없음 → robot.yaml token(dev-token) 사용. bashrc_snippet.sh 확인"
for f in $HOME/tb3_tools/mediamtx $HOME/tb3_tools/ffmpeg; do [ -x $f ] && say OK "$(basename $f)" "$f" || say WARN "$(basename $f)" "없음 → 응급 영상 송출 불가"; done
M=$(grep -oP "^\s*model:\s*\K\S+" $REPO/ros2_ws/src/tb3_vision/config/vision.yaml | head -1); M=${M/#\~/$HOME}
[ -f "$M" ] && say OK "YOLO 모델" "$M" || say FAIL "YOLO 모델" "없음: $M"
if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then say OK GPU "$(nvidia-smi -L | head -1 | cut -c1-60)"; else say WARN GPU "nvidia-smi 실패 → 비전이 CPU 로 느려짐"; fi
if command -v chronyc >/dev/null; then
  chronyc tracking 2>/dev/null | grep -q "Leap status *: Normal" && say OK "노트북 시간 동기화" "chrony 정상" || say WARN "노트북 시간 동기화" "chrony 미동기"
else
  timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -q yes && say OK "노트북 시간 동기화" "NTP 동기화됨" || say WARN "노트북 시간 동기화" "NTP 미동기 (timedatectl)"
fi

if [ -n "$PI_HOST" ]; then
  echo "== Pi ($PI_HOST)"
  R=$(ssh -o ConnectTimeout=3 -o BatchMode=yes "$PI_HOST" 'bash -ic "echo D=\${ROS_DOMAIN_ID:-0} R=\${RMW_IMPLEMENTATION:-default}; date +%s.%N"' 2>/dev/null | tail -2)
  if [ -n "$R" ]; then
    PD=$(echo "$R" | grep -oP 'D=\K\S+'); PT=$(echo "$R" | tail -1); NT=$(date +%s.%N)
    [ "$PD" = "$EXP" ] && say OK "Pi ROS_DOMAIN_ID" "$PD" || say FAIL "Pi ROS_DOMAIN_ID" "$PD (기대 $EXP)"
    SK=$(python3 -c "print(f'{($NT-$PT)*1000:+.0f}')")
    python3 -c "import sys; sys.exit(0 if abs($NT-$PT)<0.3 else 1)" && say OK "Pi 시계(ssh)" "노트북-Pi ${SK}ms (ssh 지연 포함)" \
      || say FAIL "Pi 시계(ssh)" "노트북-Pi ${SK}ms → Pi 에서 sudo chronyc makestep 또는 NTP 설정"
  else
    say FAIL "Pi ssh" "$PI_HOST 접속 실패 (키 등록·IP 확인)"
  fi
fi

echo "== ROS (토픽 ${SEC:-5}초 측정)"
while IFS=$'\t' read -r lvl name msg; do say "$lvl" "$name" "$msg"; done < <(
  python3 $HERE/preflight_topics.py --sec ${SEC:-5} --cam ${CAM_TOPIC:-/camera/image_raw/compressed} 2>&1 | grep -P '^(OK|WARN|FAIL)\t')

echo "== 서버"
DEMO_YAML=${DEMO_YAML:-$HOME/tb3_demo/robot_demo.yaml}
URL=${SERVER_URL:-$(grep -oP "^\s*server_url:\s*\K\S+" $DEMO_YAML 2>/dev/null)}
URL=${URL:-$(grep -oP "^\s*server_url:\s*\K\S+" $REPO/ros2_ws/src/tb3_core/config/robot.yaml)}
if [[ "$URL" == *SERVER_IP* ]]; then
  say FAIL server_url "$DEMO_YAML 의 SERVER_IP 를 실제 IP 로 바꾸지 않음"
else
  H=$(curl -sS -m 3 -o /dev/null -D - "$URL/" 2>&1)
  if echo "$H" | grep -q '^HTTP'; then
    say OK "서버 연결" "$URL ($(echo "$H" | head -1 | tr -d '\r'))"
    D=$(echo "$H" | grep -i '^date:' | cut -d' ' -f2- | tr -d '\r')
    if [ -n "$D" ]; then
      SK=$(( $(date +%s) - $(date -d "$D" +%s) ))
      [ ${SK#-} -le 30 ] && say OK "서버 시계" "노트북-서버 ${SK}s" \
        || say FAIL "서버 시계" "노트북-서버 ${SK}s → 명령 expires_at 판정이 어긋남 (1분 넘으면 전부 만료)"
    fi
  else
    say FAIL "서버 연결" "$URL 응답 없음: $(echo "$H" | tail -1 | cut -c1-80)"
  fi
fi

echo "== 결과: FAIL $FAILS, WARN $WARNS"
[ $FAILS -eq 0 ]

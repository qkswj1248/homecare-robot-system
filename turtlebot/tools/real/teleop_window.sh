#!/bin/bash
# map.sh start 가 새 창으로 띄우는 키보드 운전. Enter 를 눌러야 시작한다 (다른 글자를 치다가 로봇이 움직이지 않게).
HERE=$(cd "$(dirname "$0")" && pwd); cd "$HERE/../.."
cat <<'T'
========== 지도 작성: 키보드 운전 ==========
 w / x : 앞으로 / 뒤로 (누를 때마다 0.01m/s 씩)
 a / d : 왼쪽 / 오른쪽 회전
 s 또는 스페이스 : 정지      Ctrl+C : 종료
 * 0.10m/s 이하로 천천히, 전진 위주로 (카펫 후진은 미끄러짐)
 * 마지막에 HOME 마커 앞으로 돌아와 5초 멈추기

 새 터미널에서:
   bash tools/real/map.sh mark living|bedroom|med   (로봇이 선 자리 기록)
   bash tools/real/map.sh save real-home            (저장)
============================================
T
read -p "로봇 주변을 확인하고 Enter 를 누르면 운전을 시작합니다: "
bash "$HERE/map.sh" teleop
exec bash

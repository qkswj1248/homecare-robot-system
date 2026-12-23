# Step 3. 순찰 노드 + heartbeat 1~2초 HTTP 전송

## 목표
방들을 정해진 순서로 계속 도는 순찰 노드와, 로봇 상태를 1~2초마다 서버로 보내는 리포터를 만든다.

## 완료 기준
- [x] 순찰이 living → bedroom → … 로 끊김 없이 반복 (30분 이상) (데모 아레나 2방, 12/12 결정) → 30.8분 28바퀴, 실패 0
- [x] `POST /api/robot/heartbeat` 가 1~2초 주기로 전송되고, Mock 서버 로그에 `seq` 가 빠짐없이 증가 → 평균 1.000s, 서버를 일부러 끈 90초 외 누락 0
- [x] heartbeat 응답 `{"command":"none"}` 을 받아 파싱 (명령 실행은 Step 5·7) + 명령 중복 방지·만료·ACK까지
- [x] 서버가 꺼져 있어도 순찰은 멈추지 않음 → 90초 끄는 동안 2곳 도착

## 환경
- 시뮬레이션 + 노트북 Mock 서버(`mock_server/mock_server.py`, 표준 라이브러리만). 실제 Spring 서버가 준비되면 `SERVER_URL` 만 바꿈

## 할 일
- [x] 순찰 노드: 방 순서 리스트를 설정으로, Step 2 `go_to` 반복 호출, 도착 후 대기 시간 파라미터
- [x] 모드 상태 변수 `mode` (patrol / emergency / charging / idle / error) — 지금은 idle→patrol, NAV2 없으면 error
- [x] 리포터: pose(TF), nav_state·room(go_to), battery(/battery_state) → JSON → HTTP POST (별도 노드 대신 로봇 코어 노드 안 전송 스레드)
- [x] `boot_id` (프로세스 시작마다 새로), `seq` (1부터 증가), `ts` (offset 포함)
- [x] `person` 필드는 Step 4 전까지 `detected: null`, `observation_quality: "unavailable"`
- [x] `modules` (camera / navigation / pose_detection / microphone / speaker: ok / error / unknown) — camera는 토픽 수신 3초 기준, navigation은 NAV2 액션 서버
- [x] 설정 파일: `SERVER_URL`, 토큰, `robot_id`, 주기 (`tb3_core/config/robot.yaml`, 토큰은 환경변수 `TB3_SERVER_TOKEN` 우선)
- [x] heartbeat는 실패해도 재전송하지 않음 (다음 주기에 새 값 전송)
- [x] Mock 서버 만들기: heartbeat 받고 로그, 응답으로 `{"command":"none"}` (+ 필드 검사, seq 누락 집계, 10초/30초 판정, `/mock/command`로 명령 주입·ACK, events/captures 자리)

## 참고: heartbeat 필드
`robot_id`, `boot_id`, `seq`, `ts`, `mode`, `event_id`(응급 중만), `map_id`, `pose`, `room`, `nav_state`, `battery`(0~1), `person {detected, confidence, room, posture, activity, observation_quality, observed_at}`, `modules`, `command_result`

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/12 | `tb3_core` 패키지: `heartbeat.py`(HeartbeatBuilder, CommandTracker, pytest 10개), `http_sender.py`(전송 스레드), `patrol.py`(tick 기반 순찰 상태기계), `robot_node.py`(mode·순찰·heartbeat), `robot.launch.py`, `config/robot.yaml`. `mock_server/mock_server.py`, `analyze_heartbeats.py`. 90초 연동 확인(명령 주입→unsupported_command→ACK) 후 30분 시험(15분에 서버 90초 끔) | ① use_sim_time 이면 ROS 타이머가 Gazebo 시계를 따라 heartbeat 주기가 1.10s로 늘어남 → heartbeat 타이머만 STEADY 시계. ② 순찰·heartbeat·명령을 한 노드에 둔 이유: heartbeat 값이 모두 이 노드에서 정해져 노드를 나누면 동기화 문제가 생김 |
| 12/12 | **이동 속도 개선**: `/cmd_vel` 기록으로 이동 시간을 직진/제자리 회전/정지로 분해 → 1.5m 이동 23~29s 중 도착 후 목표 yaw 맞추기 회전이 5~7s(0.3~0.5rad/s, 거실 복귀는 매번 180°). `room_goals` yaw를 생략 가능하게 하고(생략 시 '온 방향'), 순찰 방 2곳 yaw 제거 → 4회 이동 합계 99.5s → 53.5s(1회 평균 24.9s → 13.4s), 'Failed to make progress' 4회 → 0. 배터리: percentage 가 비면 전압(11.0~12.6V)으로 환산하는 대체 경로 추가(가짜 토픽으로 0.5·0.73 확인) | RotationShim 컨트롤러 + 최고 속도 0.26m/s + progress checker 완화도 시험했지만 yaw 제거 후 A/B 비교에서 효과 없음(53.5s vs 55.5s) → 되돌리고 NAV2 설정은 기존 유지 |

## 결과 보고

- 완료일: 2026-12-12
- 완료 기준 충족 여부: 4개 모두 충족
- 결과물
  - 코드: `ros2_ws/src/tb3_core/` (`tb3_core/robot_node.py`, `heartbeat.py`, `http_sender.py`, `patrol.py`, `launch/robot.launch.py`, `config/robot.yaml`, `test/test_heartbeat.py`)
  - Mock 서버: `mock_server/mock_server.py`, 분석 `mock_server/analyze_heartbeats.py`
  - 로그: `step/data/step3_heartbeat_analysis.txt`, `step/data/step3_robot_log.txt`
- 재현
  ```
  killgz
  ros2 launch tb3_home sim_home.launch.py gui:=false          # 터미널 1
  ros2 launch tb3_nav nav.launch.py                           # 터미널 2
  python3 mock_server/mock_server.py --log /tmp/hb.jsonl      # 터미널 3
  ros2 launch tb3_core robot.launch.py                        # 터미널 4 (NAV2 준비되면 자동 순찰)
  curl -X POST localhost:8080/mock/command -d '{"command":"simulate_mmwave","parameters":{"x":1.2,"y":0.3}}'
  curl localhost:8080/mock/status
  python3 mock_server/analyze_heartbeats.py /tmp/hb.jsonl
  ```
- 측정값 (Gazebo, 30.8분 1회)
  - 순찰 **28바퀴, 도착 56회, 실패 0**. 1바퀴(거실↔침실 + 머묾 5초×2) 약 66초. 이동 1회 평균 27.5s, 중앙 25.8s, 최대 47.3s
  - heartbeat 1845개 생성, 서버 수신 1755개. seq 누락은 서버를 끈 구간 1곳(889~978, 90개)뿐, 역전 0
  - 수신 간격 평균 1.000s, 99% 1.058s, 최대 1.127s, 2초 초과 0개. ts→수신 지연 중앙 13ms, 최대 75ms (같은 PC)
  - 서버 끔 90초: 로봇은 ConnectionError를 한 번만 경고하고 순찰 계속(그 사이 도착 2회), 서버 재시작 후 바로 복구(seq 979)
  - 명령: simulate_mmwave 주입 → 1번 실행(아직 핸들러 없음 → failed `unsupported_command`) → 다음 heartbeat에 결과 → ACK 후 보고 중지
- 남은 문제 / 다음 스텝에 넘길 것
  - **battery 는 시뮬에서 null** (`/battery_state` 없음). 서버가 숫자만 받는다면 서버·약품 담당과 null 허용 여부 확인 필요. 실물은 turtlebot3_node 가 OpenCR 전압 측정값으로 `/battery_state` 발행(Pi ADC 불필요) → 12/21에 percentage 값이 오는지 확인
  - ~~이동이 느림~~ → 12/12 해결: 원인은 도착 후 yaw 맞추기 회전. 순찰 목표 yaw 생략으로 1회 이동 평균 24.9s → 13.4s (진행 기록 참고). Step 6 접근 정차는 사람을 바라봐야 하므로 yaw 지정 → 도착 회전 5~7s 남음
  - 순찰 지점은 방 대표 좌표 2곳뿐. 360° 둘러보기(능동 인지)는 Step 4·5에서 판단 정책 스킬로 붙임
  - Step 5: `CommandTracker` 에 `simulate_mmwave`·`end_emergency` 핸들러 등록, 응급 중 다른 명령은 `busy_emergency`. `Patrol.stop()`/`resume()` 으로 순찰 중단·재개
  - Step 7: heartbeat는 재전송하지 않지만(설계대로), events·captures 는 SQLite 큐로 재전송해야 함
  - 실물(12/21): `robot.launch.py use_sim_time:=false server_url:=http://<서버>`, `camera_topic`·`camera_msg_type` 을 Pi 카메라 토픽에 맞춤


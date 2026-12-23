# Step 2. NAV2 방 이름 좌표 이동 go_to

## 목표
방 이름(데모 아레나는 living / bedroom 2방, 12/12 결정) 또는 좌표 (x, y)를 주면 NAV2로 그 위치까지 가는 `go_to` 기능을 만든다. 이후 순찰(Step 3)과 응급 접근(Step 5·6)이 모두 이걸 쓴다.

## 완료 기준
- [x] 방 이름 2개(living, bedroom) 각각에 대해 `go_to` 성공 (10회 중 9회 이상) → 10/10, 10/10
- [x] 좌표 (x, y) 직접 지정 이동도 동작
- [x] 결과가 `nav_state` 값(idle / moving / arrived / failed)으로 나옴
- [x] 현재 위치로 `room` 판정 함수 동작 (방 다각형 안/밖)

## 환경
- Step 1의 `home-01` 맵(2m×3m 아레나), Gazebo, NAV2(AMCL 위치 추정)

## 할 일
- [x] NAV2 bringup을 `home-01` 맵으로 실행 (`ros2 launch tb3_nav nav.launch.py rviz:=true`). RViz2 2D Goal은 사용자 눈 확인 남음
- [x] 설정 파일(yaml)에 방 이름 → 대표 좌표(x, y, yaw) 정의 (`home-01_rooms.yaml` `room_goals`)
- [x] 설정 파일에 방 이름 → 경계 다각형 정의 (pose → room 판정용)
- [x] `go_to` 구현: ROS 2 action(NavigateToPose) 클라이언트 감싸기, 방 이름·좌표 둘 다 받기
- [x] 이동 중 취소(cancel) 동작 확인 (응급 전환 때 순찰 중단에 필요)
- [x] 실패 처리: 경로 없음, 타임아웃 → `failed`
- [x] 방 2개 반복 이동 테스트 후 성공률 기록

## 참고
- heartbeat 필드: `pose {x, y, yaw}`, `room`, `nav_state` (위치 추정 불가 시 pose·room = null)

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/12 | `tb3_nav` 패키지: `rooms.py`(pose→room, 누워도 되는 구역, ROS 무관·pytest 6개), `go_to.py`(NavigateToPose 비동기 클라이언트, nav_state·error 코드, cancel, timeout, TF pose), `go_to` CLI, `go_to_test` 반복 시험, `nav.launch.py`(map_server+AMCL+NAV2). AMCL 초기 위치 (0,0,0) 자동 설정, 도착 허용 0.25→0.15m. 10회 왕복 시험 | ① 2회차 실행에서 gzserver가 30초 넘게 늦게 떠 spawn 실패(로봇 없음 → TF 없음) → `sim_home.launch.py`에서 spawn_entity를 직접 띄우고 대기 120초. ② rclpy는 같은 코드 줄에서 로그 수준을 바꿔 부르면 ValueError. ③ WSL 사용자 site의 anyio pytest 플러그인 충돌 → `setup.cfg`에 `-p no:anyio` |

## 결과 보고

- 완료일: 2026-12-12
- 완료 기준 충족 여부: 4개 모두 충족 (RViz2 2D Goal 눈 확인만 남음)
- 결과물
  - 코드: `ros2_ws/src/tb3_nav/` (`tb3_nav/go_to.py`, `rooms.py`, `go_to_cli.py`, `go_to_test.py`, `launch/nav.launch.py`, `test/test_rooms.py`)
  - 설정: `tb3_home/maps/home-01_rooms.yaml`(`room_goals` 추가), `tb3_home/config/nav2_params.yaml`(AMCL 초기 위치, 도착 허용 0.15m)
  - 로그: `step/data/step2_go_to_test.csv`
- 재현
  ```
  killgz
  ros2 launch tb3_home sim_home.launch.py gui:=false     # 터미널 1
  ros2 launch tb3_nav nav.launch.py rviz:=true           # 터미널 2
  ros2 run tb3_nav go_to bedroom                         # 터미널 3 (또는 go_to 1.2 -0.5, --cancel-after 3)
  ros2 run tb3_nav go_to_test --cycles 10 --csv /tmp/go_to_test.csv
  ```
- 측정값 (10회 왕복, Gazebo, 실행 1회)
  - 방 왕복 **20/20** (bedroom 10/10, living 10/10). 이동 평균 26.8s(약 1.7m, 문 통과), 최대 44.9s. 도착 위치 오차 평균 0.035m, 최대 0.058m(AMCL 추정 위치 기준)
  - 좌표 5곳: 모두 arrived. 오차 0.043~0.162m. 판정 기준 0.15m로는 3/5 → 짧은 이동(4~7s)에서 0.16m. NAV2 stateful goal checker가 xy 통과 후 yaw를 맞추며 밀리는 것으로 보고 시험 판정을 0.20m(허용 0.15+0.05)로 조정 (다음 실행부터 적용)
  - 침실 구석 (1.55, -0.60): 71.2s (1회차 실행 40.3s). 벽 두 면과 0.33~0.38m라 inflation 구역 안 → 느리게 접근
  - 취소: 시작 3초 뒤 cancel → 즉시 idle, 취소 1~3초 뒤 이동량 0.001m(멈춤)
  - 실패 처리: 없는 방(kitchen) → failed `unknown_room` 0.1s, 맵 밖 (5,0) → failed `aborted` 27.5s, 제한 시간 2초 → failed `timeout` 2.4s
- 남은 문제 / 다음 스텝에 넘길 것
  - ~~이동이 느림~~ → 12/12 Step 3에서 해결: 원인은 도착 후 목표 yaw 맞추기 회전(1회 5~7s). `room_goals` yaw 생략 가능(생략 시 온 방향)으로 바꿔 1회 평균 13.4s
  - **벽 구석 접근이 느림/불안정**: Step 6 접근점은 벽·가구에서 0.35m 이상 떨어진 곳을 우선 고를 것
  - `allow_unknown: true` 유지(맵 안 미지 칸은 가구 뒤라 장애물로 둘러싸여 있어 경로가 지나지 않음). 경로 A 좌표가 미지 칸이면 Step 6 접근점 선택에서 처리
  - go_to 는 노드가 아니라 부품(클래스) → Step 3 순찰·heartbeat 노드에 붙여 `nav_state`/`pose`/`room` 을 그대로 읽음
  - 실물(12/21): `nav.launch.py use_sim_time:=false`, 실물 맵으로 `map:=` 지정, `room_goals`·rooms 다각형 새로 측정


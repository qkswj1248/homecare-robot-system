# Step 1. Gazebo TurtleBot3 SLAM 맵 생성

## 목표
Gazebo의 TurtleBot3 Waffle로 집 모양 월드를 돌며 SLAM 맵을 만들고, 이후 스텝에서 계속 쓸 맵 파일을 저장한다.

## 완료 기준
- [x] `home-01.pgm` + `home-01.yaml` 저장됨 (map_id = `home-01`)
- [x] 방 4개(living / bedroom / kitchen / bathroom)가 맵에서 구분되고 벽이 끊김 없이 닫혀 있음 (시뮬 특유의 북쪽 외벽 점선 현상은 아래 '남은 문제' 참고)
- [x] 저장한 맵을 다시 불러와 RViz2에 띄울 수 있음

## 환경
- 노트북, Ubuntu 22.04, ROS 2 Humble, Gazebo, TurtleBot3 패키지
- `TURTLEBOT3_MODEL=waffle` (실물과 맞춤)

## 할 일
- [x] ROS 2 Humble, turtlebot3, turtlebot3_simulations, slam_toolbox(또는 cartographer), nav2 설치 → 이미 설치돼 있었음 (WSL2 Ubuntu 22.04)
- [x] 기본 `turtlebot3_house` 월드로 실행 확인 → **쓰지 않기로 함**: 로봇이 집 밖 마당에서 출발하고 남쪽이 뚫려 있어 닫힌 맵이 안 나옴
- [x] 방 4개 구조를 가진 월드 선택 또는 간단히 수정 → 7×6m 4방 월드 `home_01` 직접 생성 (침대·소파 = 누워도 되는 구역)
- [x] SLAM 실행 후 teleop으로 전체 구역 주행 → teleop 대신 NAV2 경유점 자동 순회(16곳)로 재현 가능하게
- [x] `ros2 run nav2_map_server map_saver_cli -f home-01` 로 저장
- [x] 맵 파일을 저장소에 커밋, 맵 이미지에 방 경계 메모 → `maps/home-01_rooms.yaml` + `home-01_annotated.png`
- [x] (메모) 실물 축소 맵에서 같은 과정을 12/21에 반복해야 함: 소요 시간 기록 → 아래 측정값

## 참고
- 인터페이스: heartbeat의 `map_id`, 맵은 PNG+YAML 수동 등록 (서버 관제 화면에 같은 맵을 올림)

## 재현 방법 (WSL 터미널)
```bash
# 빌드 (최초 1회 / 파일 추가 시). ~/ros2_ws/src 는 이 저장소의 ros2_ws/src 로 심볼릭 링크
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash

# T1: Gazebo (gui:=false 면 화면 없이)
ros2 launch tb3_home sim_home.launch.py
# T2: SLAM
ros2 launch tb3_home slam.launch.py
# T3: 자동 순회 (손으로 하려면 대신 ros2 run turtlebot3_teleop teleop_keyboard)
ros2 launch tb3_home explore.launch.py
# 순회 끝나면 저장 (--free 0.196 필수: 아래 '막힌 점' 참고)
cd ~/ros2_ws/src/tb3_home/maps && ros2 run nav2_map_server map_saver_cli -f home-01 --free 0.196
# 방 경계 겹친 이미지 + 맵 통계
ros2 run tb3_home annotate_map --map home-01.yaml --rooms home-01_rooms.yaml --out home-01_annotated.png
# 저장한 맵만 다시 띄우기 (colcon build 다시 한 뒤)
ros2 launch tb3_home view_map.launch.py
```

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/11 | `tb3_home` 패키지 생성(월드 생성기, sim/slam/explore/view_map launch, slam_toolbox 설정, 자동 순회 노드, 맵 주석 도구). home_01 월드에서 slam_toolbox + NAV2 자동 순회로 맵 작성·저장, map_server+RViz2 재로딩 확인 | ① gzserver가 `model://ground_plane`·`sun` 때문에 온라인 모델 DB를 조회하다 멈춤 → 월드에 바닥·조명 직접 정의 + `GAZEBO_MODEL_DATABASE_URI=''`. ② map_saver 기본 `free_thresh 0.25`로 저장하면 다시 불러올 때 미지(205)가 빈칸으로 읽힘 → `0.196`(TurtleBot3 공식 맵과 동일). ③ RViz2 GLSL 링크 오류 로그는 WSLg에서 뜨지만 표시는 정상 |
| 12/12 | **데모 아레나 기준으로 월드·맵 재작성**: 강의장 구석 2m×3m(실측 전 보수적 추정), 침실+거실 2방, 벽 높이 0.35m(가방·상자 30~40cm). 칸막이 문 0.8m. 침대·소파·탁자는 280mm 마네킹이 누울 크기. NAV2 설정을 `config/nav2_params.yaml`로 복사해 inflation 0.55/1.0→0.35, local costmap 3→2m. 경유점을 `config/explore_waypoints.yaml`로 분리. slam minimum_travel 0.3→0.2. 자동 순회 11/11 성공(188초), 재로딩 검증 | ① 기본 inflation(0.55/1.0m)이면 0.8m 문과 1.2m 폭 침실 전체가 고비용 구역이 됨 → 0.35(로봇 반지름 0.22+여유). ② `setup.py`가 `maps/*`를 모두 설치하다 지워진 `.data` 때문에 빌드 실패 → yaml/pgm/png만 설치. ③ 라이다 높이 0.132m(URDF) → 벽·가구는 0.15m 이상이어야 맵에 찍힘 |
| 12/12 | **아레나 단순화**: 소파·탁자 제거(데모 역할 없음·작은 방에서 여유 구역이 순찰·다시 보기 지점을 잠식), 침대를 침실 오른쪽 위 모서리에 틈 없이 붙임(`gen_world.py` 가 벽 안쪽 면 기준으로 계산). 월드 재생성 → 자동 순회 11/11 성공(212초) → 맵 재저장, `home-01_rooms.yaml` 침대 구역 갱신·소파 구역 삭제 | 실물 아레나도 침대 역할 상자 하나만 둔다 |

## 결과 보고

- 완료일: 2026-12-11 (12/12 데모 아레나 2m×3m·2방으로 재작성, 아래 "12/12 재작성" 참고. 그 아래 12/11 측정값은 이전 7×6m 4방 월드 기록)
- **12/12 재작성 (현재 맵)**
  - 월드: 바깥 벽 중심선 x[-1.0, 2.0] × y[-1.0, 1.0], 칸막이 x=0.8(문 y[-0.4, 0.4]). 거실 1.8×2.0m, 침실 1.2×2.0m
  - 맵: 59×38px = 2.95×1.90m, origin (-0.951, -0.958). 점유 358 / 빈칸 1700(4.2㎡) / 미지 184 px. 재로딩한 `/map`도 같은 값
  - 출발점에서 빈칸 1697/1700칸 도달(두 방이 문으로 연결). 벽 닫힘: 1px 팽창 시 닫힘(0px에서는 남쪽 벽 1칸 새는 점선 현상, 이전 맵과 같은 원인)
  - 자동 순회 11/11 성공, 188초
  - 이미지: `step/img/step1_home-01_annotated.png` 갱신
  - 남은 문제: 아레나 실측(12/21) 후 `gen_world.py`의 X0~Y1·PARTITION_X·DOOR만 바꿔 다시 생성. 실물 벽이 가방·상자라 틈이 있으면 라이다가 새므로 틈을 막을 것
- 완료 기준 충족 여부(12/11): 3개 모두 충족. 단 벽 닫힘은 "빈 공간이 맵 밖으로 새지 않음" 기준(아래 측정값)이고, 북쪽 외벽 두 구간이 점선으로 보임
- 결과물
  - 패키지: `ros2_ws/src/tb3_home/` (월드 `worlds/home_01.world` ← `tb3_home/gen_world.py`, launch 4종, `config/slam_toolbox.yaml`)
  - 맵: `ros2_ws/src/tb3_home/maps/home-01.pgm`, `home-01.yaml`
  - 방 경계·누워도 되는 구역: `ros2_ws/src/tb3_home/maps/home-01_rooms.yaml`
  - 이미지: `step/img/step1_home-01_annotated.png`(방 경계 겹침), `step/img/step1_rviz_reload.png`(map_server 재로딩 RViz2 화면)
- 측정값
  - 맵: 138×118px, 0.05 m/px = 6.90×5.90m, origin (-2.46, -1.46). 점유 1321 / 빈칸 11416(28.5㎡) / 미지 3547 px
  - 재로딩한 `/map`도 같은 값(점유 1321 / 빈칸 11416 / 미지 3547)
  - 출발점에서 빈칸만 따라 퍼지면 11414/11416칸에 닿음 = 네 방이 문으로 모두 연결됨
  - 자동 순회 16/16 성공, 318초(벽시계) + 북쪽 벽 보정 주행 11곳 약 3분. 셋업 포함 맵 1장에 약 10분
  - map 좌표 == Gazebo 월드 좌표(로봇을 (0,0) yaw 0에서 시작). 설계상 외벽 안쪽 면 6.85×5.85m과 맵 크기 6.90×5.90m 일치
- 남은 문제 / 다음 스텝에 넘길 것
  - **북쪽 외벽 점선**: 침대–옷장 틈, 변기–욕조 틈 위쪽 벽(맵 맨 윗줄)이 22칸 비어 보임. 노이즈 없는 시뮬 라이다에서 벽면이 격자 칸 경계에 걸려 비스듬한 레이저가 빈칸으로 덮어쓴 현상. 맵 가장자리라 NAV2가 그 너머로 갈 수 없어 주행 영향은 없음. 실물 라이다는 노이즈 때문에 벽이 1~2칸 두께로 찍혀서 덜 생길 것으로 예상
  - 가구 뒤 벽(선반·소파 뒤)은 보이지 않아 미지로 남음. Step 2에서 NAV2 planner `allow_unknown`을 저장된 맵 기준으로 다시 검토(true면 미지 칸을 지나는 경로가 나올 수 있음)
  - Step 2: `home-01_rooms.yaml`의 `rooms` 다각형으로 pose→room 판정. 방 대표 좌표(go_to 목표)는 아직 없음
  - Step 5: `lying_allowed_zones`(bed, sofa)를 경로 B 판정에 사용
  - 12/21 실물: 같은 slam.launch.py를 `use_sim_time:=false`로 사용. 방 경계는 RViz "Publish Point"로 모서리를 찍어 새 rooms 파일 작성. 자동 순회 경유점은 실물 맵에 맞게 새로 정하거나 teleop 사용
  - slam_toolbox 포즈그래프(`home-01.posegraph`/`.data`, 9MB)는 로컬에만 두고 git 제외

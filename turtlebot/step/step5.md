# Step 5. 응급 시작 두 경로 (A 좌표 이동, B 순찰 중 발견)

## 목표
두 감지 경로가 모두 같은 `emergency_started` 이벤트로 응급 모드를 시작하게 한다.
- 경로 A: 관제 화면 데모 버튼(mmWave 대체) → heartbeat 응답 `simulate_mmwave {x, y}` → 순찰 중단 → 좌표로 이동
- 경로 B: 순찰 중 "누워도 되는 구역" 밖에서 누운 사람 발견 → 정지 → 10초 관찰 → 움직임 없으면 응급

## 완료 기준
- [x] 경로 A: `simulate_mmwave` 수신 후 `emergency_started` 전송까지 2초 이내, 좌표 쪽으로 출발 → 0.40~0.52초(서버가 명령을 실어 보낸 뒤 이벤트 수신까지, 5회), 접근점 도착 오차 0.73m(목표 0.7m)
- [x] 경로 B: 구역 밖 누움 + 10초 정지 시 `emergency_started` (source=robot_camera) → evidence {lying, floor, stationary, unknown}, 사람 위치 추정 오차 0.07~0.10m
- [x] 경로 B: 침대·소파 구역 안의 누움, 10초 안에 움직인 경우는 응급 아님 → 침대 위 70초 신고 없음, 관찰 중 흔들기 → dismiss(moved_within_observation)
- [x] 두 경로 모두 `mode` 가 emergency 로 바뀌고 heartbeat에 `event_id` 가 실림
- [x] 응급 중 다른 명령은 `command_result` failed(`busy_emergency`)

## 환경
- 시뮬레이션 + Mock 서버, 경로 B는 Gazebo 카메라 또는 웹캠 입력

## 할 일
- [x] 상태기계: patrol → (A/B 트리거) → emergency (`robot_node.py`, 판단은 `policy.py` 의 decide → 고정 스킬 7개)
- [x] heartbeat 응답에서 `command_id`, `command`, `expires_at`, `parameters` 파싱, 같은 `command_id` 중복 실행 금지, 만료 명령 무시 (Step 3 `CommandTracker` + `guard`)
- [x] 경로 A: `simulate_mmwave` → 순찰 `go_to` 취소 → `event_id` 발급 → `emergency_started` (source=simulation, severity=suspected, target={x, y}, evidence=null) → 좌표로 이동 (좌표에서 0.7m 접근점, 빈 곳 고르기는 Step 6)
- [x] 설정 파일에 "누워도 되는 구역"(침대·소파) 다각형 정의 (`home-01_rooms.yaml` lying_allowed_zones, 여유폭 `zone_margin` 0.2m)
- [x] 경로 B: posture=lying 확정 + 사람 위치가 구역 밖 → 로봇 정지 → 10초 관찰 → 키포인트 거의 불변이면 `emergency_started` (source=robot_camera, severity=emergency, target=추정 위치, evidence 필수)
- [x] `event_id` 형식 `evt-YYYYMMDD-NNNN`, `message_id` = `{event_id}-01` 부터 (날짜별 번호를 `~/.tb3/event_ids.json` 에 남겨 재시작해도 이어서)
- [x] Mock 서버에 데모 버튼 대용 엔드포인트(다음 heartbeat 응답에 simulate_mmwave 싣기) — `/mock/command`, 이벤트 필드 검사·409·`/mock/events`·명령→이벤트 지연 측정 추가
- [x] 이벤트 전송은 사진·영상 준비를 기다리지 않고 즉시 (`events.py` EventSender 스레드, 메모리 큐·순서 보장·재시도. SQLite 큐는 Step 7)

## 참고: events 필드
`event_id`, `message_id`, `robot_id`, `ts`, `type`, `source`(robot_camera / mmwave / watch / manual / simulation), `severity`(suspected / emergency / unknown), `abnormal_type`(fall_suspected / abnormal_posture / unresponsive / help_requested / unknown), `mode`, `map_id`, `pose`, `room`, `target`, `evidence {posture, surface, activity, voice_response}`, `detail`

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/14 | 활동 미감지 출동 `check_resident` (interface G절): 사고를 열고(`source=activity_alarm`, `unresponsive`) 방을 차례로 둘러봄 → 사람을 보면 그 위치로 경로 A 접근, 없으면 `person_not_found`(`checked_rooms`). 침대(가구 위)는 시점 바꾸기 없이 사진 1장. 함께 고침: 경로 A 접근점도 문 통로 제외, suspected 바닥 발견은 사진 이동 전에 제자리 관찰(13초), 격상 판정을 '10초 연속'에서 '최근 10초 중 70%'로. 시뮬 5장면(바닥·침대·빈집·2B·2A) 통과 `step/data/check_resident_sim.txt`, 단위 시험 109개 | ① 비전 activity 가 정지한 마네킹에서도 stationary/moving/unknown 으로 흔들려 '10초 연속'이 깨졌음 → 창 비율로 ② 둘러보기 지점 발밑(약 0.3m 안) 바닥은 카메라에 안 보임 → 마네킹은 room_goals 에서 0.6m 이상 ③ 침대 위 사람은 바닥 좌표가 안 나옴 → 로봇 앞 1m 추정 (노드가 죽던 문제) ④ Mock 서버에 `activity_alarm` 허용 추가(실서버도 G절 합의 필요) |
| 12/12 | **구현**: `policy.py`(판단 정책: 관찰 요약 JSON → 고정 스킬 continue_patrol/stop_and_observe/approach/keep_observing/reposition/report_emergency/dismiss, `Finding` 관찰 누적), `events.py`(event_id 발급·이벤트 JSON·전송 스레드), `geometry.py`(사람 박스 아래점 바닥 투영·접근점·다시 보기 지점), `robot_node` 상태기계·`simulate_mmwave`/`end_emergency` 핸들러·`busy_emergency` guard, Mock 서버 이벤트 검사. `spawn_figure` 에 z(가구 위) 인자. 단위 테스트 tb3_core 37개·tb3_vision 30개 | 설계: 깊이가 없어 사람 위치는 박스 아래점을 바닥에 투영(카메라 높이 0.107m). 박스 아래점이 수평선 위면 가구 위(surface=furniture) — 로봇 카메라가 침대(0.15m)보다 낮아서 가능 |
| 12/12 | **Gazebo 통합 시험 디버깅**: ① 정지 마네킹이 `moving` → 이웃 프레임 비교가 키포인트 떨림(2~10px)을 움직임으로 셈 → 창 앞·뒤 절반 중앙 위치 비교, 기준 0.05, 작은 박스는 대각선 최소 200px. ② 이동 취소 뒤에도 로봇이 4~10초 천천히 회전(w 0.06rad/s) → 오도메트리로 정지 확인 후 대기 2.5초, 0 속도 1초 송신. ③ 1m 넘게 멀면 사람이 작아 판정 불안 → `approach` 스킬(0.7m 까지 다가가 관찰). ④ 정면 누움은 멈춘 자리에서 미발견 → '놓침'도 다시 보기 대상(능동 인지), 다시 보기 지점은 여러 각도·거리 후보 중 벽·구역에서 떨어진 곳. ⑤ 관찰 중 엉뚱한 박스가 사람 위치를 덮어씀 → 확정 검출·0.5m 이내만 반영. ⑥ 움직임은 자세와 무관하게 1초 이상일 때만 | 시뮬 결과가 실행마다 흔들림(좁은 아레나에서 다시 보기 지점 도달·검출 각도). 마지막 2회는 5장면 통과(직전 1회는 B2·B3·B4 실패 후 ⑤ 수정) |
| 12/12 | **시연 중 발견 3건 수정 + 아레나 단순화**: ① 정지 마네킹 `moving` 오판 재발 → `/cmd_vel` 0 뒤에도 로봇이 실제로 0.02~0.07rad/s 회전(Gazebo, odom·TF 확인) → 비전이 오도메트리 yaw 로 키포인트를 되돌려 움직임 계산(`posture.py` 회전 보정, `activity_score` 출력), `still_ang` 0.02→0.1. 그래도 사람이 화면 밖으로 밀려나 놓침 → 관찰 중 사람 쪽 방향 유지(`_face_person`, 최대 0.06rad/s). ② 관찰이 끝나지 않음(누움인데 activity unknown 40초) → 한 자리 상한 `observe_timeout_sec` 30 → 다시 보기 → 다 쓰면 바닥 누움 합계 10초 이상이면 `severity=suspected` 신고, 아니면 dismiss. ③ dismiss 직후 같은 사람을 다시 잡음 → 무시 목록에 처음·마지막 위치 둘 다, 위치 추정은 영상 시각의 로봇 위치(`go_to.pose_at`, `image_stamp`). 다시 보기는 이미 본 방향과 45° 이상 다른 곳만. 아레나: 소파·탁자 제거, 침대를 모서리에 붙임 → 맵 재작성(B1 은 침대 위). 단위 테스트 tb3_core 41·tb3_vision 32 | 5장면 통과, B4 224→106초, B2 41→28초. 시뮬 로봇이 한 번 바퀴 고착(명령 받는데 바퀴 속도 0) → 재시작으로 해소 |
| 12/12 | **끼임 감지·사람 가상 장애물**: `stuck.py`(명령 대비 오도메트리 무이동 3초 = 끼임, 라이다 뒤쪽 거리) → 복구(뒤 0.35m 넘게 비면 10cm 후진, 아니면 제자리 회전) → 하던 일 계속, 연속 3회(또는 순찰 연속 실패 3회)면 `mode=error`·`modules.navigation=error`, 60초마다 재시도. 누운 사람 추정 위치 둘레 0.15m 를 `/virtual_obstacles` 점구름으로 → `nav2_params.yaml` obstacle_layer `person` 관측원(마네킹은 라이다에 안 보여 경로가 사람 위로 날 수 있었음). 바닥 투영이 방 밖이면 후보 무시. `still_ang` 0.1→0.4. 단위 테스트 tb3_core 46 | 시뮬 끼임: 라이다에 안 보이는 10cm 상자로 재현 → 1회 실행에서 감지 3회 → error 확인, 다른 2회는 바퀴가 상자를 타고 넘거나(마찰 1e5) NAV2 자체 복구로 움직여 감지 안 됨(길만 막힘 → 그 지점만 실패하고 순찰 계속). error 뒤 재시도는 시뮬 미확인. 실물은 엔코더 오도메트리라 바퀴 헛돌기는 못 잡음. 5장면 통과(B4 49초, B2 28초) |
| 12/13 | **설계 결정 7·12·13번 반영** (`step/design_decisions.md`): ① 사람 고르기: 세 방향 검출을 모두 합쳐 같은 사람은 IoU로 하나만, 누움 후보(conf 0.30 이상)를 conf와 상관없이 우선(`pose_core.select_people`). 원본에 확정 누움이 없으면 서 있는 사람이 있어도 회전 추론. 곁 사람 판단(`posture._others_near`, 로그만). ② 움직이면 dismiss하던 규칙 삭제 → 바닥 누움을 처음 본 뒤 60초 동안 회복 못 하고 움직임을 봤으면 suspected(`lying_on_floor_cannot_get_up`, evidence activity=moving), 같은 시점에서 누움 → 앉음·서 있음 3초면 `posture_recovered` dismiss, '10초 정지'는 이어서 셈. ③ `spots.py`: 같은 자리 '판단 못 함' dismiss 10분 안 3번 → suspected(`repeated_unconfirmed`), 관제 종료 자리 30분 무시(앉거나 선 사람을 본 뒤 다시 누우면 새 낙상). `robot.launch.py extra_params`(시뮬 덮어쓰기 `tools/sim/sim_overrides.yaml`). 장면 B3 기대 결과 변경, B5(누움 → 일어섬) 추가. 단위 테스트 tb3_core 93·tb3_vision 36 | 6장면 통과(`step/data/step5_sim_result.txt`): B3 흔들기 62.9초 뒤 suspected, B5 교체 4초 뒤 posture_recovered. 처음엔 60초를 '누움 확정 합계'로 셌는데, 흔들면 확정이 끊겨 80초 중 11초만 쌓임 → '처음 본 뒤 지난 시간'으로 바꿈. 새 파라미터 `recover_sec`가 끼임 복구용과 겹쳐 노드가 죽음 → `posture_recover_sec`. 시뮬 종료 뒤 무시 300초면 같은 자리를 쓰는 B3 → B2가 막혀 60초로 |
| 12/14 | **독 대기 (컨셉 '평소 독에서 대기')**: `idle_behavior: dock`(기본 patrol, 기존 데모 그대로)이면 mode=idle로 독 앞 목표점(NAV2, rooms 파일 `dock.front`) → 제자리 yaw 맞춤 → `dock.py` 저속 직진(정면 0.18m 2프레임 정차, 벽 접촉 끼임 인정, 독 밖 끼임 1회 재시도, 최소 전진 0.45m 미만 blocked) → heartbeat `docked=true`. 출동 명령이면 0.55m 후진 이탈 뒤 응급 흐름, 해제 뒤 다시 독. 독 안에서 켜지면 정면 거리로 바로 docked, 정차 중 밀려나면 docked 해제. 시뮬 월드 거실 아랫벽에 독 홈(폭 0.42, 깊이 0.35)·입구 45° V자 가이드. 조향: 맵 중심선 따라가기 → 가이드·홈 안에선 라이다 좌우 거리로 가운데(유지), 방향은 오도메트리 기준. agy 리뷰 반영(정렬 중 위치 없음·시간 초과 시 진입 안 함, 0 속도 유지와 명령 충돌, 재시작 때 독 안, 조향 순수 함수로 dock.py, 값 전부 robot.yaml). 시뮬: 독 장면 2회(정차 → 좌표 → 이탈·출동 → 해제 → 재정차) 통과 `step/data/dock_sim.txt`, 순찰 운영 회귀 1·2B·2A·check 통과 `step/data/dock_regression_sim.txt`. 단위 테스트 tb3_core 131 | 처음엔 회전 0 직진 → 시뮬 로봇이 혼자 돌아 가이드 끝에 걸렸는데 최소 전진 0.15 라 docked 오판. 방향 고정만 하면 NAV2 도착 옆 오차(0.15)를 못 고쳐 입구 모서리에 낌, AMCL 중심선은 AMCL 이 5~10cm 어긋나 낌 → 라이다 좌우 거리로 해결. 출동 이탈이 끼임으로 1회 실패해 독 안에 남은 채 NAV2 가 계속 실패 → 이탈 재시도 1회 + 독 안이면 정차·후진으로 회복. 독 진입 1회 30~45초. 실물은 엔코더 오도메트리·V자 가이드 마찰이 달라 12/21 확인 |
| 12/14 | **복약 배달 흐름 (interface G절)**: 순수 모듈 `medication.py`(접수 → 독 이탈 → 할머니 자리 `med_spot` 0.7m 접근점 → 사람 확인 시 음성 토픽 `/tb3/speech`·로그 + `state=delivered` 확정 → 15초 대기 → 독 복귀, 미발견 시 제자리 360° 1회 탐색 후 `person_not_seen`, 전달 전 응급 인터럽트·주행 실패 시 `aborted`, `delivered` 뒤에는 응급이 나도 상태 유지), `heartbeat.py` `medication` 필드(다음 배달까지 유지), `robot_node.py` `deliver_medication` 명령(`not_docked`/`busy_emergency` 가드, 배달 중 `mode=idle` 유지), Mock 서버 `/mock/status`·로그 표시, `demo_scenario.py` `med` 장면. 시뮬: 독+복약(`dock,med`: 전달·미발견 모두) 통과 `step/data/med_sim.txt`, 순찰 회귀 1·2B·2A·check 통과 `step/data/med_regression_sim.txt`. 단위 테스트 tb3_core 141·tb3_nav 9 | 독 정차 중 시뮬 회전 드리프트로 틀어진 각도를 후진 이탈(`_leave_dock`) 기준으로 삼으면서 독 옆벽 마찰과 AMCL 위치 오차(+23cm)가 생겨 반복 이탈 뒤 독 재진입이 `blocked` 되던 문제 → 진입 때 맞춘 독 중심축 방향(`_dock_yaw`)을 후진 이탈에서도 유지해 해결(4회 연속 독 이탈·재진입 재시도 0회). 실제 스피커 재생은 음성 모듈 작업 때 `/tb3/speech` 구독으로 연결 |
| 12/15 | **HOME 전환: 3면 독 홈·V자 가이드 → 평평한 벽 HOME + ArUco 마커 + 정면 라이다** (agy 구현, Claude 검증·보완): 거실 아랫벽 평평한 구간에 ArUco(DICT_4X4_50, ID=0, 8cm, 중심 높이 12cm) 부착, `aruco.py`(solvePnP IPPE_SQUARE, 카메라 편심 보정), `dock.py` `front_wall_angle`(정면 라이다 직선 맞춤)·`marker_lateral_offset`·`WallHeadingHold`, 진입은 NAV2 `dock.front` → 마커 쪽 회전 → 0.04m/s 직진(라이다 벽 각도로 방향, 마커 옆 오차로 중심선, 0.24m 안은 맞춘 축으로 마무리) → 정면 0.18m 정차. 카메라는 정렬·진입 동안만 구독(로봇 안 판정, 송출 없음), 정차 중에는 라이다로만 방향 유지. 이탈 0.38m 직선 후진. 월드·rooms 파일 평평한 벽으로 복원, 실물 인쇄본 `step/img/aruco_home_id0.png`. 시뮬: HOME 정차 7/7(재시도 0, 벽 충돌 0), Gazebo 실제 위치 옆 오차 -2.0~-0.4cm(약 투입구 허용 ±6.5cm), 정차 18초 뒤 yaw 오차 0.019~0.026rad, `dock,med` 회귀 통과. 결과 `step/data/aruco_home_sim.txt`. 단위 시험 tb3_core+tb3_pi 157 · tb3_nav 9 | ① 정차 뒤 시뮬 로봇이 스스로 돌아 yaw 가 ±15° 벗어남(앞 모서리~벽 1.3cm) → 정차 중 라이다 방향 유지 추가. ② 그 보정이 진동(정차 3번에 82회 시작): 라이다~벽 0.16m 에서 30° 섹터는 벽 위 점이 ±4cm 뿐이라 잡음 σ1cm 로 각도가 ±0.07rad 흔들림(허용 0.06) → 정차 중에는 80° 섹터(잡음 0.012rad) + 시작 0.06/멈춤 0.02 히스테리시스로 16회(실제 드리프트 보정만)로 줄임. ③ 옆 오차가 -1~-2cm 로 한쪽(오른쪽)에 치우침(원인 미확인, 허용치 안). ④ heartbeat pose 는 AMCL 이라 3~5cm 어긋나 보임(정렬 자체는 정확). 실물 LDS-02 면 최소 거리 0.16m 가 정지 거리와 겹침 → 12/21 확인 (concept.md) |
| 12/19 | **애매한 경우에만 VLM 보조 판단** (`TEAM_SHARED/vlm_ambiguity_plan.md`): `vlm_client.py`(llama-server에 사진 1장 + JSON 스키마, 3초 넘거나 형식이 틀리면 None), `policy.py`(답이 없으면 기존과 같음, 위험 쪽으로만: 시점별 누움 후보·가려짐이면 다시 보기 1번 더·마지막 판단 dismiss → suspected), `robot_node.py`(별도 스레드, 다시 보기·마지막 판단 직전에만 최대 4초 대기, 신고는 안 기다림), `geometry.look_from_rank`, 설정 `vlm_enabled: false`. Ubuntu 실측: VRAM 합계 4549MiB, 응답 중앙값 1.21초, 형식 위반 0/20, 마네킹 인식 18/18 | 미리 빌드된 llama.cpp는 glibc 2.38 필요 → pip CUDA 13.0으로 소스 빌드(`tools/vlm/install.sh`). 사람 주변 자른 사진을 같이 보내면 `frame_edge` 가림으로 오답 → 전체 한 장. 시뮬 가림 장면 비교는 남음 |
| 12/19 | **YOLO 단독 vs YOLO+VLM 인식 비교** (`tools/vlm/compare/`, 결과 `TEAM_SHARED/vlm_ambiguity_plan.md` 10절): Gazebo 정답 장면 90장(누움 3자세×몸 방향 5×거리 3, 부분·완전 가림, 서 있음, 빈 장면)을 한 시점 단위로 비교. 넘어짐 검출 YOLO 70% → YOLO+VLM(설계대로, 호출 11%) 81%, 오경보 0/15 그대로. 매 장 VLM이면 96% | 차이는 호출 조건 때문(YOLO가 0.30 미만이면 순찰이 안 멈춤). 발이 카메라 쪽 옆으로 누움은 둘 다 못 잡음. 완전 가림은 빈 장면과 사진이 같아 판정 불가. 같은 이름 모델을 지우자마자 다시 만들면 Gazebo 화면에 옛 모델이 남음 → 장면마다 다른 이름 |
| 12/19 | **후보(0.30~0.55) 자세 미확정에서도 VLM 질문** (비교 실험 제안 a, `vlm_candidate_stop`, VLM 켜졌을 때만): 순찰 중 후보만 보이는 바닥 위 sitting/unknown → 멈춰 VLM에 묻고, 바닥 누움이면 기존 규칙대로, 아니면·실패면 그 자리를 거두고 순찰(`vlm_candidate_not_fallen`). 단위 시험 +5(전체 208), 비교 재채점 81% → 84%(오경보 0/15), Gazebo 주입 E2E 확인 | 거두는 것은 VLM이 만든 멈춤만이라 비대칭 원칙 안. 헛후보 하나에 약 3초. 다가가기 목표에 못 가면 첫 질문이 빠지던 것을 고침 |

## 결과 보고

- 완료일: 12/12
- 완료 기준 충족 여부: 5개 모두 충족 (Gazebo + Mock 서버 + 비전 노드 통합 시험)
- 결과물
  - 코드: `tb3_core/tb3_core/{policy,events,geometry}.py`, `robot_node.py`(상태기계), `config/robot.yaml`(Step 5 값), `test/test_step5.py`
  - 비전 보완: `tb3_vision/posture.py` 움직임 판정(절반 중앙값), `vision_node.py` frame_box 출력
  - Mock: `mock_server/mock_server.py` (이벤트 검사, 409, `/mock/events`, `end_emergency` 의 `event_id: "current"`)
  - 시험: `tools/sim/step5_sim_run.sh` + `step5_sim_test.py` (WSL: `bash tools/sim/step5_sim_run.sh`, 결과 `~/tb3_sim_out`)
  - 기록: `step/data/step5_sim_result.txt`, `step/data/step5_events.json`
- 시험 장면 (마지막 실행, 5/5 통과)

  | 장면 | 결과 |
  |---|---|
  | A 경로 A `simulate_mmwave (1.5, 0.0)` | 명령→이벤트 0.46s, mode=emergency·event_id, 접근점 도착(좌표에서 0.73m), 응급 중 두 번째 명령 busy_emergency, end_emergency → patrol |
  | B1 침대 위 누움(z 0.15) | 70초 신고 없음 (박스 아래점이 수평선 위 → furniture) |
  | B3 바닥 누움 + 관찰 중 흔들기 | dismiss(moved_within_observation), 신고 없음 |
  | B4 머리가 로봇 쪽 누움(정면) | 정면에선 자세 불명 → 옆으로 다시 보기 → lying 확정·정지 → 10초 → 신고 (배치 후 49초, 처음 224초 → 106초 → 49초) |
  | B2 바닥 옆으로 누움 | 1.2m → 다가가서 관찰 → 10초 → 신고 (배치 후 28초), 위치 오차 0.07m, 종료 후 40초 재신고 없음 |
- 측정값: 경로 A 명령→`emergency_started` 0.35~0.52s(8회), 경로 B 사람 위치 추정 오차 0.06~0.10m(8회), 이벤트 대기열 투입 1ms(B)·200~380ms(A, 순찰 취소·접근 포함)
- 남은 문제 / 다음 스텝에 넘길 것
  - 시뮬 결과가 실행마다 흔들리던 원인(로봇 미끄럼 회전 → 움직임 오판·사람 놓침)은 회전 보정·방향 유지로 해결. 데모 전 리허설로 마네킹 위치·방향은 확인
  - 시뮬 로봇은 명령 없이도 0.05rad/s 안팎(최대 0.37)으로 저절로 돈다(Gazebo, 캐스터 마찰 0 으로는 안 고쳐짐). 판단은 회전 보정·방향 유지·`still_ang` 0.4 로 영향 안 받게 함. 실물에서 재현되는지 12/21 확인
  - 끼임 감지는 바퀴가 멈추는 경우만 확실(시뮬 1회 확인). error 뒤 60초 재시도 흐름은 시뮬 미확인, 기울어진 상태에서 라이다 뒤쪽 빔이 바닥을 찍어 후진 대신 회전을 고른 것으로 추정
  - 경로 A 접근점은 좌표에서 로봇 쪽 0.7m 직선 위 한 점 → Step 6 에서 costmap 기준 빈 접근점·0.7m 둘레 선택, arrived/nav_failed 이벤트
  - `camera_height`·화각은 시뮬 값 → 12/21 실물 실측해서 `robot.yaml` 갱신 (바닥 투영 정확도가 여기에 달림)
  - 움직임 판정은 키포인트 중앙값이라 팔 하나 움직임은 못 잡음
  - evidence.surface 값으로 floor / furniture / unknown 을 씀 → 서버·약품 담당과 값 목록 합의 필요
  - end_emergency 기본 동작만 (영상 정리·재전송 큐는 Step 7)


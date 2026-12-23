# Step 6. 사람 곁 정차 + WebRTC 스트리밍 + 사진 전송

## 목표
응급 모드에서 사람 곁 접근점에 정차하고, 실시간 영상을 MediaMTX로 송출하며, 얼굴이 보이는 첫 유효 사진을 즉시 서버로 올린다. 추가 각도는 안전할 때만 찍고 `capture_done` 으로 마친다.

## 완료 기준
- [x] 대상 좌표에서 0.7m 떨어진 빈 접근점에 정차 → `arrived` (실패 시 `nav_failed`)
- [x] 사람 확인 → `person_found` / `person_not_found` (판단 변경 시 `assessment_updated`)
- [ ] 응급 시작~종료 동안 WebRTC 영상 송출, 관제 화면 지연 1초 안팎 (코드·stream_id 완료, MediaMTX·ffmpeg 설치 후 지연 측정 남음)
- [x] 첫 유효 사진(얼굴 키포인트 보임)이 `person_found` 직후 업로드됨
- [x] 추가 사진 최대 3장, 촬영 전체 60초 상한, `capture_done` 에 실제 장수·실패 사유

## 환경
- 시뮬레이션으로 접근 로직 개발 → 12/21~23 실물 Pi 카메라로 영상·사진 확인
- MediaMTX는 노트북에서 실행 (WHIP 송출)

## 할 일
- [x] 접근점 계산: 대상 좌표 둘레 0.7m 원에서 costmap상 빈 점 선택
- [x] 경로 A에서 사람이 안 보이면: 제자리 360° 탐색 → 좌표 반경 1m 접근점 2곳 → 그래도 없으면 `person_not_found`
- [x] `person_found` 에 evidence 채우기 (경로 A는 여기서 처음 채움)
- [ ] MediaMTX 설치·실행, 카메라 스트림을 WHIP으로 송출 (`stream_id` 는 `emergency_started` 의 detail에) — `streamer.py`(ffmpeg H.264 → MediaMTX RTSP 입력, 관제는 MediaMTX WebRTC/WHEP 로 시청), `tools/sim/install_stream_tools.sh` 작성. 설치·실측 남음
- [x] 유효 사진 판정: 사람 detected + 얼굴 키포인트(코·눈·귀) 보임, 640×480 JPEG 품질 80
- [x] `POST /api/robot/captures` multipart (meta JSON 문자열 + image). `emergency_started` ACK 이후에만 업로드
- [x] 추가 각도: costmap상 안전한 점만, 목표 90° 간격, 좁으면 전신 포기하고 근접 촬영
- [x] `capture_done` 이벤트 전송
- [x] 얼굴이 안 보이는 자세(엎드림 등)에서의 처리 결정 후 기록
- [ ] (12/21 HW) Pi 카메라(OV5647, 고정 초점) 0.7m 초점 확인: 마네킹 0.7m에서 선명도(Laplacian 분산) 측정, 흐리면 렌즈를 돌려 0.7m에 맞춤. 조명이 어두우면 노이즈가 커지니 데모 조명도 함께 점검
- [ ] (12/21 HW) Pi4 USB 스피커 · 녹화 LED(`tb3_pi`) 실물 점검 (코드 작성 없이 확인만):
  - 설치: `sudo apt install alsa-utils python3-libgpiod` → `tb3_pi`를 Pi의 `~/turtlebot3_ws/src`에 복사해 `colcon build --packages-select tb3_pi`
  - 스피커: `aplay -l`로 USB 카드 번호를 찾아 `config/pi_io.yaml` `audio_device`에 기입(`plughw:N,0`) → `aplay -D plughw:N,0 med_reminder.wav` 청취 및 `alsamixer` 음량 조절, `audio` 그룹 권한 확인
  - 녹화 LED 배선 및 점검: **GPIO18(물리 핀 12) → 330Ω 저항 → 빨간 LED 긴 다리(+), 짧은 다리(-) → GND(물리 핀 14)** (단일 LED라 MOSFET 불필요). `ls -l /dev/gpiochip0` 권한 확인(안 되면 `gpio`·`dialout` 그룹 또는 udev 규칙), `ros2 topic pub --once --qos-durability transient_local /tb3/rec_led std_msgs/Bool "{data: true}"` 점등 확인
  - 실행 및 녹음본 교체: bringup 옆에서 `ros2 launch tb3_pi pi_io.launch.py`(노트북 `robot_node`와 같은 `ROS_DOMAIN_ID`), 실제 녹음본(22050Hz mono 16bit WAV)은 같은 파일 이름으로 `sounds/` 덮어쓰기

## 참고: captures meta
`event_id`, `capture_id`(UUID), `robot_id`, `ts`, `seq`, `total`(촬영 중 null), `pose`, `room`, `detection {detected, confidence, bbox [x1,y1,x2,y2]}`

## 설계 결정 (12/13 인터뷰)
원칙: **애매하면 suspected 로 알리고 관제가 등급으로 거른다** (신고 누락이 오신고보다 나쁨). 관제는 suspected 를 받으면 실시간 영상으로 확인한다. 알람 피로는 관제 등급(emergency 경고음 / suspected 조용히)으로 줄인다. 서버 쪽 내용은 `step/interface_memo.md`.

| 주제 | 결정 | 범위 |
|---|---|---|
| 경로 B 확정 못 함 | 증거는 **시점 누적(OR)**: 어느 시점에서든 확정 누움(0.55)이 쌓이면 suspected. 약한 후보(0.30대)만 있으면 **서로 다른 시점 2곳 이상**에서 잡혀야 suspected | 필수 · **구현됨** (`policy.final_call`) |
| suspected 뒤 시점 바꾸기 | 최대 **2곳·60초**, 끝나면 **얼굴 보인 자리 우선, 그중 conf 최고** 자리로 복귀해 영상 유지 | 필수 · **구현됨** (`PhotoSession`, suspected 이거나 얼굴 사진 없을 때만 이동) |
| 경로 A 격상 | 로봇이 바닥 누움 + 10초 정지 확인 → `assessment_updated` emergency | 필수 · **구현됨** (`EmergencyFlow` 'upgrade', 경로 B suspected 에도 적용) |
| 얼굴 안 보이는 사진 | 가장 잘 보인 사진이라도 올림, `capture_done.reason=face_not_visible` | 필수(구현됨) |
| 인터페이스 정리 | `capture_done.detail` 은 `{total, reason}` 만, 나머지 이벤트 detail 은 null | 필수(구현됨) |
| 확인 질문 | 바닥 누움 + 10초 정지 → 즉시 suspected → Pi 스피커(USB 미니 스피커 구입 예정, 녹음 음성) "괜찮으세요?" → 무응답 10초·"도와줘" → emergency. 물을 수 없으면 묻지 않고 바로 emergency | 도전 |
| 응답 입력 | 데모는 노트북 키보드 → 나중에 관제 버튼(`person_response` 명령, 합의 필요). 로봇 몸체 버튼·손 쪽 0.3m 접근(로봇 앞면 기준)은 설계로만 (17.5cm 마네킹은 버튼을 못 누름) | 도전 |
| "괜찮다" 검증 | 옆자리로 이동해 **누움→앉음 변화**를 확인(머리·발 쪽 시점의 sitting 오판 때문에 같은 시점의 '앉음'은 불인정). 60초 안에 못 앉으면 emergency. 옆자리가 없으면 suspected 로 낮추고 관제가 종료 | 도전 |
| 자동 종료 뒤 | 로봇이 `emergency_ended`(reason self_recovered), 서버는 "확인 필요" 표시. 그 자리 좌표를 **30분 휴식 표시**(다가가거나 묻지 않음) | 도전 |
| 바닥 생활 | 요 자리는 침대처럼 '누워도 되는 구역'에 미리 등록 | 설정 |
| 데모 | 녹화 영상. '괜찮다' 장면은 거실(옆자리 확보 가능)에서, 앉은 자세 마네킹 추가(시뮬 모델 + 3D 프린트) | 도전 |
| 일정 | Step 7 먼저, 남는 시간(12/17~18)에 도전 기능 | |

- 침실 실측 기하(`step/data/step6_photo_spots.png`): 벽 두께 0.15 라 침실 안쪽 폭 1.05m, 로봇 중심이 설 수 있는 폭 0.6m → 사람 둘레 옆자리는 물리적으로 없음
- ~~열린 질문~~ → 12/13 결정됨(`step/design_decisions.md` 11~14): 확정 누움 누적 몇 초면 suspected 인가(지금 10초), 바닥 누움 + 움직임(B3) 을 suspected 로 할지, 같은 자리 반복 dismiss 처리, 30분 휴식 중 그 자리에서 다시 넘어지는 경우

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/13 | **응급 중 흐름·사진·영상 코드**: `emergency.py` `EmergencyFlow`(접근 → arrived/nav_failed → 사람 확인 `person_found` / 360° 탐색 → 반경 1m 접근점 2곳 → `person_not_found`, 확인 뒤 자세 변경 3초 → `assessment_updated`), `PhotoSession`(첫 사진 얼굴 보이면 즉시, 추가 각도 ±90°·180°(막히면 ±30°, 0.7→0.5m 근접), 60초 상한, `capture_done`), `geometry.approach_candidates`(costmap 0~100 에서 빈 점, 가까운 순, 60° 간격, 찾아본 자리 0.5m 제외), `captures.py`(multipart, emergency_started ACK 뒤에만, 422·5xx 30초 backoff 후 `~/tb3_captures/pending` 보관, 400·401·403·409 재시도 안 함), `streamer.py`(응급 시작~종료 ffmpeg → MediaMTX, `stream_id`=event_id 를 emergency_started detail 에, ffmpeg 없으면 stream_id 생략). vision_node 가 사람 확정 프레임을 `/vision/capture/compressed`(640x480 q80) 로, 관찰에 `frame_face_ok`. Mock 서버: captures multipart 검사(meta 필드·JPEG 640x480), 모르는 event_id 422, `--capture-dir`, `/mock/captures`. 단위 테스트 tb3_core 62 (업로드↔Mock 서버 포함). Gazebo `tools/sim/step6_sim_run.sh` B6·A6·AN 통과 | 얼굴 안 보이는 자세: 첫 자리에서 6초 기다려 얼굴 없으면 최고 신뢰도 사진이라도 올리고 `capture_done.reason=face_not_visible`(관제가 상황은 보게). 추가 각도는 침실(가로 1.2m)에서 모두 막힘(비용 99~100 = 칸막이·바깥벽·침대에 닿음) → 1장 + `some_angles_unsafe`. 샌드박스 WSL 에 ffmpeg·MediaMTX 없음(sudo 비밀번호 필요) → 설치 스크립트만, 영상 실측 남음. 경로 B 는 다른 접근 없이 관찰 자리에서 바로 person_found (이미 1m 안에서 10초 봄) |
| 12/13 | **인식 실패 시 신고 정책 인터뷰 + 인터페이스 정리**: 위 '설계 결정' 표. 이벤트 detail 을 명세대로 줄임(`capture_done` 은 {total, reason}, 나머지 null), `emergency_ended.severity` 는 그 사고의 마지막 severity. 서버·약품 담당용 `step/interface_memo.md`. 침실 사진 자리 그림 `step/data/step6_photo_spots.png` | 저장 맵(`home-01.pgm`)이 동쪽 벽 안쪽 면(x≈1.94)에서 끝나 그 너머 costmap 값 없음 (주행 영향 없음) |
| 12/13 | **필수 결정 3가지 구현**: ① `policy.final_call` — 다시 보기를 다 쓰고도 결론이 안 나면(놓침·관찰 시간 초과·누움 아님 지속) 바닥 누움 확정 시점 합계 `suspect_lying_sec`(10초) 이상 또는 약한 후보(0.30)가 서로 다른 시점 `cand_views_min`(2)곳에서 각 1초 이상 → suspected 신고, 아니면 dismiss (서 있음·누워도 되는 구역·움직임은 그대로 dismiss). ② `PhotoSession` — 시점 바꾸기 최대 2곳(`photo_extra_max` 3→2)·60초, emergency + 얼굴 사진 있으면 안 움직임, 끝나면 얼굴 보인 자리 우선·conf 최고 자리로 복귀. ③ `EmergencyFlow` — 사람 확인 뒤 바닥 누움 확정 + 정지 + 로봇 정지 10초 → 'upgrade' → 노드가 severity suspected 일 때만 `assessment_updated`(severity=emergency). 단위 테스트 69. Gazebo: Step 6 B6·A6·AN 통과(A6 격상 확인, 응급 시작 후 약 98초), Step 5 B1·B4·B2·A 통과, B3 는 단독 재시험 통과 | B3 첫 실행 실패 원인 = 장면 A 종료 뒤 300초 무시 구역(목표 (1.5, 0) ↔ 마네킹 (1.85, −0.45) 0.57m < 반경 0.6m) → Step 5 기본 장면 순서를 A 맨 끝으로. 경로 A 의 person_found evidence 는 도착 순간 자세가 애매하면 posture unknown (격상 때 lying 으로 다시 보냄) |
| 12/13 | 설계 결정 3·4번 구현: 어두움 = 관찰 불가(`too_dark`), 경로 A 야간 조명(`/tb3/light`), 미발견 이유 `too_dark`, 촬영 LED(`/tb3/rec_led`), 사진 금지 방 `privacy_zone`. 시뮬 밤(`tools/sim/night`) N1 조명 켜고 발견·N2 조명 없이 `too_dark` 통과 | 디지털로 어둡게 한 영상은 YOLO가 그대로 잡아 임계값 근거가 못 됨 → 웹캠 실측 도구 `tools/testset/dark_sweep.py` |
| 12/14 | **영상 송출 시작 시점 변경(interface H절, 사생활 송출 규칙)**: 출동(`emergency_started`) 때가 아니라 바닥 `person_found`(경로 A는 `arrived`, 격상 때도) 때 켜고 그 이벤트 detail에 `stream_id`. 가구 위·누워도 되는 구역·사진 금지 방에서 발견하면 송출 안 함. 녹화 LED는 송출 중에만(`Lights.update(sending=)`). 재시작 이어 가기는 송출 중이었을 때만 다시 켬. WSL에 `install_stream_tools.sh`로 ffmpeg·MediaMTX 설치 → 시뮬 5장면 통과, 실제 MediaMTX 송출 확인 `step/data/privacy_stream_sim.txt`. 단위 시험 110개 | 이전 시뮬은 ffmpeg가 없어 송출 자체를 시험하지 못했음 |
| 12/15 | **음성 재생·녹화 LED(`tb3_pi`) 및 출동 음성 고지(interface H절)**: 경량 패키지 `tb3_pi`(`rclpy`·`std_msgs`만 의존) 추가 — `speech.py`·`speech_node.py`(`/tb3/speech` 클립 키 → WAV 경로 해석, `aplay`/`log` 비차단 최신 우선 재생, 실패 시 경고 1회 후 계속), `led.py`·`led_node.py`(`/tb3/rec_led` transient_local+reliable 구독 → `python3-libgpiod` v1/`log` 폴백, 시작·종료 시 강제 소등, active_low 지원), `tools/make_placeholder_sounds.py`(22050Hz mono 16bit 1초 자리표시 WAV 2종). `tb3_core`: 복약 음성을 클립 키(`med_voice_clip: med_reminder`)로 전환하고 `_start_emergency`에서 `dispatch_notice_sources`(`[simulation, activity_alarm]`) 출동 시 `dispatch_notice` 발행(경로 B·재시작 복구는 미발행). 시뮬 `demo.sh`에 `pi_io.launch.py backend:=log` 연동, `dock,med`(`med_reminder` 1회) + `1,2B,2A,check`(2B 미발행, 2A `dispatch_notice` 1회 및 `rec_led` True→False) 모두 통과 `step/data/speech_led_{med,reg}_sim.txt`. 단위 시험 tb3_core 142·tb3_pi 9 | `demo_scenario.py` 종료 시 `rclpy.spin` 보조 스레드가 살아 있는 채 `destroy_node`를 먼저 부르면 C++ 종료 예외가 나던 점 → `try_shutdown` → `join` → `destroy_node` 순서로 정리. 실물 USB 스피커·GPIO18 점검은 12/21 HW 할 일로 이관 |

## 결과 보고

(진행 중, 12/13 중간 기록)
- Gazebo 장면 (`step/data/step6_sim_result.txt`):
  | 장면 | 결과 |
  |---|---|
  | B6 경로 B 바닥 누움 | emergency_started → person_found → 사진 2장(첫 자리 얼굴 X 6.5s, 다른 시점 (1.34, 0.17) 에서 얼굴 O 39.9s) → capture_done {total 2, some_angles_unsafe} |
  | A6 경로 A + 마네킹 | 접근점 (1.00, −0.07) 도착(좌표에서 0.71m) → person_found → 사진 1장(얼굴 X, conf 0.73, ±90° 막힘) → capture_done {total 1, face_not_visible} → **바닥 누움 10초 정지 확인 → assessment_updated emergency** |
  | AN 경로 A + 사람 없음 | 도착 → 360° 탐색 → 접근점 2곳 → person_not_found (80초), 종료 때 capture_done {total 0, person_not_found} |

- 완료일:
- 완료 기준 충족 여부:
- 결과물 (코드 경로, 영상·스크린샷, 로그):
- 측정값:
- 남은 문제 / 다음 스텝에 넘길 것:


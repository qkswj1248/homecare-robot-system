# Step 4. YOLO Pose 낙상(누움) 필터 — 노트북 웹캠

## 목표
노트북 웹캠(및 Gazebo·Pi 카메라 토픽)으로 yolo26m-pose(12/12 기본 모델 변경)를 돌려 사람의 자세(standing / sitting / lying / unknown)와 움직임을 판정하는 모듈을 만든다. 로봇과 독립된 모듈이라 Step 1~3과 병행한다.

## 완료 기준
- [x] 웹캠 실시간 추론, 노트북 GPU에서 10fps 이상 → 14.0fps (m + 매 프레임 회전 추론, 최악 조건)
- [x] 서 있음 / 앉음 / 바닥 누움을 각각 10회 중 9회 이상 맞게 판정 → 서기 10/10·눕기 10/10 (피규어), 앉기 6/10 → 재측정 **10/10** (사람, 다리가 보이게, conf 0.89~0.92) ✅
- [x] 잠깐 숙이기·넘어질 듯한 동작은 `lying` 으로 확정되지 않음 (시간 누적 필터) → 옆모습 1차 **0/10** → 허리 굽힘 규칙 추가 + 단위 테스트로 대체. 사람 재측정은 **데모 범위 밖**(대상은 피규어, 경로 B 는 신고 전 10초 정지 관찰로 한 번 더 거름)
- [x] 출력이 heartbeat `person` 필드 형태로 나옴 → `/person_observation` → 로봇 노드 → Mock 서버 heartbeat 에서 확인
- [x] 마네킹(3D 프린팅) 사진에서도 사람으로 잡히는지 확인 → 실물 웹캠·Gazebo 메시 모두

## 환경
- 노트북 웹캠, GPU(VRAM 6GB), Ultralytics
- 실물 터틀봇은 Pi 카메라라 깊이(depth) 없음 → RGB 키포인트만으로 판정. Pi4는 압축 이미지 약 5fps 전송, 추론은 노트북

## 할 일
- [x] Ultralytics 설치(윈도우 `.venv` + WSL pip 사용자 설치 torch 2.6 cu124), yolo26m-pose 웹캠 실행 확인
- [x] 설정 파라미터로 분리: 모델 경로, `imgsz`, conf 임계값, 프레임 창 크기, 비율 임계값 (`tb3_vision/config/vision.yaml`)
- [x] 사람 conf 임계값 0.55~0.60 사이에서 조정 → 0.55 (후보 0.30 2단계)
- [x] 주 판정: 키포인트 수평 판정 (어깨·엉덩이 중심을 잇는 몸통 축 각도가 수평에 가까우면 누움) — 35° 이내
- [x] 보조 판정: bbox W/H > 1.25 (몸통이 안 보일 때). 추가: standing 은 W/H 0.8 이하일 때만 (발이 카메라 쪽 누움 오판 방지)
- [x] 시간 누적: 최근 10~15프레임 중 70% 이상 lying 이면 `posture=lying` 확정 → **시간 기준 2초 창**으로 변경(12/12, Pi 5fps 의 10프레임 = 2초. 프레임 기준이면 웹캠 14fps 에서 0.86초가 됨), conf 0.55 이상 프레임만
- [x] `activity` (moving / stationary): 키포인트 이동량으로 판정 (Step 5 경로 B의 10초 관찰에 사용) — 로봇 정지 중에만 의미
- [x] `observation_quality`: valid / occluded(키포인트 부족) / unavailable(카메라 없음)
- [x] 얼굴 키포인트(코·눈·귀) 보임 여부 함수 (Step 6 유효 사진 판정에 사용) — `face_ok`
- [x] 입력을 웹캠 ↔ ROS 2 이미지 토픽(Gazebo 카메라, 실물 Pi 카메라)으로 바꿀 수 있게 구조화 — raw/compressed 토픽 + `image_source`(녹화 영상), 윈도우 웹캠은 `figure_3d/live_posture.py` (같은 판정 코드)
- [x] 판정 결과 녹화 영상 남기기 (발표 자료용) — `record_path` 파라미터, `live_posture.py` 의 r 키. 예시 `step/data/step4_record_sample.mp4`

## 참고: person 필드
`detected` (관찰 불가 null, 유효 관찰에서 미발견 false), `confidence`, `room`, `posture`, `activity`, `observation_quality`, `observed_at`

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/12 | 175mm 마네킹 실물 웹캠 측정(`figure_3d/measure_figure.py --suite`, Logi C270, yolo26n-pose, 장면별 10초). 윈도우 `.venv`(torch 2.6 cu124, ultralytics 8.4) | **선 자세**: 30·50cm conf 0.90, 검출 100%, 얼굴 키포인트 100%, 몸통 88°. 100cm conf 0.69, 검출 70%. 빈 장면 오탐 0. **누운 자세**: 4장면 모두 검출 0%. 원인은 흐림이 아니라 방향이었음. 같은 프레임을 90° 돌리면 50cm conf 0.52~0.91(가장 흐린 프레임도 0.91). 샤프닝·imgsz 1280·s/m 모델은 효과 없음. 100cm 누움과 머리가 카메라 쪽(단축)은 돌려도 0.36 이하 → 회전 TTA 후보, 280mm 마네킹 검토 |
| 12/12 | 회전 추론(원본+시계·반시계 90°, conf 최고 결과의 키포인트를 원본 좌표로 되돌려 몸통 각도 판정) 구현, 9장면 재측정(`runs/20261212-104147`). 저장 프레임 재분석으로 모델(n/s/m)·45° 회전·imgsz 1280 비교. 실시간 전후 비교 창 `figure_3d/compare_live.py` | **n+회전**: 옆으로 누움 30cm 100%, 50cm 12~90%(좌우 편차), 70cm 0%, 대각선 0%. 빈 장면 오탐 0, 선 자세 100% 정상(회전 conf 최대 0.19). **s+회전**: 50cm 62~95%, 70cm 55%(후보 91%), 대각선 73%. **m+회전**: 옆으로 누움 50·70cm 100%, 대각선 55%(후보 100%). 45° 회전과 imgsz 1280은 효과 없음 → **모델 크기가 핵심**. 3장 추론 비용은 n 대비 s +11%, m +28%(절대값은 노트북 GPU 절전 상태에 따라 70~330ms로 흔들림), VRAM 최대 268MB. **남은 문제**: 머리가 카메라 쪽 → 모든 조합 확정 0%(m 후보 27%). **발이 카메라 쪽 → 원본에서 conf 0.86 '서 있음'으로 오판**(몸통 77°, 단축으로 세로로 보임). 이번 측정은 카메라가 로봇 눈높이보다 높게(내려다보는 각도) 놓여 이 오판을 키웠을 수 있음 → 로봇 높이에서 재확인 필요 |
| 12/12 | **판정 모듈·ROS 비전 노드·시뮬 마네킹**: `tb3_vision` 패키지(`pose_core.py` 회전 추론 fallback·2장 batch·자세 분류, `posture.py` 시간 누적 PostureTracker, `vision_node.py` → `/person_observation` JSON, `image_source.py` 녹화 영상 입력, pytest 13개). Gazebo: 175mm STL 마네킹 모델 + `spawn_figure.launch.py`(standing/lying_back/front/side, 위치·방향), 로봇 카메라를 Pi 카메라처럼 640×480·54°·10fps 로. `robot_node` 가 `/person_observation` 으로 heartbeat `person`·`modules.pose_detection` 채움. 윈도우 웹캠 시험 `figure_3d/live_posture.py`. WSL 에 torch 2.6 cu124 + ultralytics 8.4 (numpy<2 고정) | ① `package.xml` 주석에 하이픈 두 개(`--user`)를 써서 XML 파싱 실패 → colcon 이 일반 python 패키지로 인식, ament 경로 미등록. ② torch 설치 명령줄에 `/opt/ros/humble/` 문자열이 있어 `killgz` 가 설치 프로세스까지 종료 → 설치 명령에 ROS 경로 넣지 말 것. ③ 발이 카메라 쪽 누움이 '서 있음'으로 오판되던 것: 박스 비율(서 있음 0.49 vs 0.94)로 standing 차단 → unknown (시뮬에선 허벅지가 수평으로 보여 sitting) |
| 12/12 | **웹캠 실측 1차 + 판정 보완**: 서기 10/10, 눕기 10/10(피규어, conf 0.73~0.92), 앉기 6/10(사람, 나머지 standing 3·unknown 1). 시간 누적 창을 프레임 12장 → **2초**로(`window_sec`, `activity_sec` 1.5초, 이동량은 5fps 간격으로 환산). standing 은 허벅지가 보이고 60° 이상일 때만(`standing_min_thigh_deg`). 테스트 24개(5·10·14fps 파라미터화) | 앉기 오판 원인: 침대에 앉아 무릎·허벅지 키포인트가 이불에 가려짐 → 몸통만 세로라 standing. 새 규칙으로는 unknown(오판은 막지만 정답도 아님) → 의자에 앉아 다리 전체가 보이게 재측정. 프레임 기준 창은 14fps 에서 0.86초라 1초 숙이기가 확정될 수 있었음 |
| 12/12 | **웹캠 실측 2차**: 앉기 10/10(의자·다리 보임). 옆모습 숙이기 **0/10** — 10회 모두 lying 확정. 허리 굽힘 규칙 추가: 몸통이 수평이어도 허벅지가 세로(60° 이상)이고 무릎이 엉덩이보다 아래면 unknown(`bend_min_thigh_deg`). 회귀 확인: 저장한 실물 마네킹 누움 프레임 lying 수 변화 없음(옆 22·24·22·20, 대각선 11), 웹캠 눕기 10/10 그대로. 테스트 26개 | 원인: 프레임 판정이 몸통 축만 봄 → 허리 굽힘(몸통 수평)이 프레임마다 lying. 굽힌 채 2초 넘게 있으면 시간 누적 창으로도 못 막음. 누운 사람은 다리도 눕고, 무릎을 세워도 무릎이 엉덩이보다 위라 구분 가능 |
| 12/12 | **Gazebo 재시험(규칙 보완 후)**: 옆으로 누움 50·70cm, 등 대고 옆모습, 대각선 45° → 4/4 lying 확정(누움 비율 100%, conf 0.81~0.91). 서 있음 2/2 standing, 빈 장면 미발견. 머리·발이 카메라 쪽 → 2/2 sitting 오판(이전과 같음). heartbeat person 연동 확인. `step/data/step4_sim_vision.csv` 갱신 | 정면 방향 누움이 unknown 이 아니라 sitting 으로 나옴 → Step 5 정책에서 '누워도 되는 구역 밖 바닥의 sitting/unknown' 도 다른 각도에서 다시 보기 대상으로 |
| 12/14 | **실인체 저시점 측정**(`figure_3d/viewpoint_human.py`, 혼자 촬영, SPACE 로 촬영마다 시작): 웹캠 바닥 높이 11cm(로봇 카메라 높이), 몸 중심까지 1.8m, yolo26m-pose + 회전 fallback, 시나리오 S1 옆·S2 머리가 카메라 쪽·S3 발이 카메라 쪽 × 2회, 10초씩. 결과 `step/data/step4_viewpoint_human.csv`(영상은 개인 촬영이라 `figure_3d/runs/` 에만, git 제외) | **6/6 모두 검출 100%, 누움 확정 약 1.9초**(conf 중앙 옆 0.74~0.79, 머리 0.81~0.84, 발 0.71~0.72). 12/12 마네킹의 '머리·발이 카메라 쪽 0%'는 **실인체·로봇 높이에서는 재현되지 않음** → 마네킹 축척(카메라가 상대적으로 높고 가까움)의 산물일 가능성. 주의: 1명·2회·1거리·밝은 방. 팔을 접은 머리 쪽 1회는 누움 프레임 70%(확정 기준 경계), 팔·다리를 벌린 촬영이 더 잘 잡힘. 발 쪽은 하체만 보이고 화면 밖으로 잘렸는데도 잡힘 |
| 12/14 | **실인체 가림 측정 S6**(같은 스크립트, 바닥 11cm): 침대 옆 바닥에 누운 같은 몸을 S6A(침대가 몸을 가리는 카메라 자리) → S6B(카메라만 옮겨 몸 전체가 보이는 자리) 각 2회. 결과 `step/data/step4_viewpoint_occlusion_human.csv` | **S6A**: 1회 미검출(검출 4%, 후보 conf 0.48 = 관찰 품질 occluded), 1회는 검출 84%·누움 확정이지만 conf 0.61(확정 기준 0.55 근처), 몸통·얼굴 키포인트 없이 다리 박스 비율로만 누움 판정 → 유효 사진(얼굴) 불가. **S6B**: 2/2 검출 100%·누움 확정 2초, conf 0.86~0.87, 몸통 각도·얼굴 확인. → '가림이 판정을 흔들고, 시점을 옮기면 확정+얼굴 사진 확보'의 실인체 근거. 주의: 1명·2회. 기록 메모는 '하체 가림'이지만 영상에서 보이는 것은 다리이고 상체가 침대 뒤에 가려짐 |

## 결과 보고

- 완료일: 12/12
- 완료 기준 충족 여부: 5개 중 3개 충족(10fps, person 필드, 마네킹 인식). 자세 9/10 충족(서기 10·앉기 10·눕기 10). 숙이기는 1차 0/10 → 규칙 보완·단위 테스트로 대체(사람 재측정은 데모 범위 밖). Gazebo 누운 피규어: 옆·대각선 4/4, 머리·발이 카메라 쪽 0/2(sitting 오판 → Step 5 능동 인지)
- 결과물
  - 코드: `ros2_ws/src/tb3_vision/` (`tb3_vision/pose_core.py`, `posture.py`, `vision_node.py`, `image_source.py`, `config/vision.yaml`, `launch/vision.launch.py`, `test/test_posture.py`)
  - 시뮬: `tb3_home/models/mannequin_175/`, `tb3_home/launch/spawn_figure.launch.py`, `sim_home.launch.py`(Pi 카메라 설정)
  - 로봇 연동: `tb3_core/robot_node.py` (`/person_observation` → heartbeat person)
  - 윈도우 웹캠: `figure_3d/live_posture.py`
  - 결과: `step/data/step4_sim_vision.csv`, `step/img/step4_sim_vision_grid.jpg`, `step/data/step4_record_sample.mp4`
- 재현
  ```
  # 윈도우 웹캠 (사람 실측)
  cd figure_3d && ../.venv/Scripts/python live_posture.py --camera 1 --trials 10
  # 시뮬
  killgz
  ros2 launch tb3_home sim_home.launch.py
  ros2 launch tb3_home spawn_figure.launch.py pose:=lying_side x:=0.5 y:=0.0 yaw:=1.57
  ros2 launch tb3_vision vision.launch.py
  ros2 topic echo /person_observation
  ros2 run rqt_image_view rqt_image_view /vision/annotated/compressed
  ```
- 측정값
  - 웹캠(윈도우, m + fallback): 14.0fps, 추론 중앙 67ms(회전 3장), 서 있는 사람은 회전 없이 약 30ms
  - Gazebo(WSL, 로봇 (0,0)에서 +x, 마네킹 0.5~1.0m): 빈 장면 미발견, 서 있음 50·100cm standing(0.92·0.88), 옆으로 누움 50·70cm lying(0.80·0.91), 등 대고 옆모습 lying(0.87), 대각선 45° lying(0.86). 머리가 카메라 쪽·발이 카메라 쪽 → sitting 오판(0.69·0.87). 처리 6.4~8.0fps(카메라 7Hz가 상한), 추론 51~87ms
  - 저장한 실물 프레임(m + fallback): 옆으로 누움 50·70cm lying 확정, 대각선 후보 100%·확정 58%(→ 다가가서 다시 보기 대상), 머리가 카메라 쪽 미발견, 발이 카메라 쪽 standing → 새 규칙으로 unknown
  - 녹화 영상 입력(image_source, 압축 5fps) → lying 확정, mp4 녹화 확인
- 남은 문제 / 다음 스텝에 넘길 것
  - **머리·발이 카메라 쪽 누운 자세는 어떤 모델로도 lying 이 안 나옴**(미발견·sitting·unknown) → Step 5 판단 정책: '바닥 위 사람인데 자세 불확실'이면 옆으로 돌아가 다시 보기(능동 인지). (12/15 정정: 이 결과는 175mm 마네킹·Gazebo 기준이고, 12/14 실인체 로봇 높이 측정에서는 6/6 확정. 그래서 고정 카메라 대비 근거로 쓰지 않고, 마네킹 데모 대응 정책으로만 유지한다. 대외 근거는 가림 우회(설계 결정 1번, S6))
  - 시뮬 렌더(무광 흰 메시)는 실물보다 잘 잡힘(대각선 100% vs 실물 58%) → 시뮬은 흐름 시험용, 정확도 근거는 실물
  - `activity` 는 로봇이 움직이는 중엔 의미 없음 → Step 5 에서 정지 후 관찰할 때만 사용
  - person.room 은 '로봇이 있는 방'으로 근사(깊이 없음). 사람 위치 추정이 필요하면 Step 6 에서 bbox 아래쪽 + 카메라 높이로 바닥 거리 추정 검토
  - WSL 에서는 웹캠(`/dev/video*`)이 안 보임(usbipd 필요). 웹캠 실시간은 윈도우 `live_posture.py`, ROS 경로는 녹화 영상(`image_source`)으로 시험


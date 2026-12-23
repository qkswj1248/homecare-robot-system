# agy 인계: 음성 재생 · 녹화 LED (12/14 작성)

이 문서 하나로 작업을 시작할 수 있게 썼다. **A절은 구현**이고, **B절은 문서 검토만** 한다(코드·CLAUDE.md 수정 없음).
먼저 다음을 읽는다.
- `CLAUDE.md`
- `step/concept.md`의 "하드웨어" 절(USB 스피커·녹화 LED)과 "남은 일" 절
- `step/interface_memo.md` H절(사생활 송출 규칙, 출동 음성 고지)
- `tb3_core/lights.py`

---

# A. 구현: 음성 재생 · 녹화 LED

## 지금 상태 (로봇 코어 쪽은 이미 토픽을 낸다)
- `robot_node`는 다음 토픽을 발행한다.
  - `/tb3/rec_led`(`std_msgs/Bool`, latched = transient_local): 영상을 송출하는 동안 True. 판단은 `lights.py` `Lights.update(sending=)`가 한다.
  - `/tb3/light`(Bool, latched): 야간 조명. **실물로는 달지 않는다.** 구독자도 만들지 않는다.
  - `/tb3/speech`(`std_msgs/String`, 보통 QoS depth 10): 지금은 복약 배달 때만 `med_voice_text` 문구("약 드실 시간입니다")를 그대로 싣는다(`robot_node.py`의 `kind == 'say'` 처리).
- 토픽을 받아서 실제로 소리를 내거나 LED를 켜는 쪽은 **아직 없다.** 이번 작업은 그 받는 쪽과 출동 음성 고지다.

## 정해진 것 (바꾸지 말 것)
- 스피커는 **Pi4에 USB로 단다.** 소리는 **미리 녹음한 WAV**를 재생한다. TTS는 쓰지 않는다.
- 녹화 LED는 **Pi4 GPIO에 빨간 LED 하나**를 단다. 송출 중에 켠다. 판단은 이미 `lights.py`에 있으므로 Pi 쪽은 토픽 그대로 켜고 끄기만 한다.
- 출동 음성 고지 문구는 "안심 로봇이 확인하러 갑니다"(interface H절). 경로 A(`simulate_mmwave`)와 활동 미감지(`check_resident`)로 출동할 때 한 번 낸다.
  - 경로 B(순찰 중 발견)는 이미 그 자리에 있으므로 고지하지 않는다.
  - 응급 중 재시작 이어 가기(`robot_restarted`)에서도 다시 내지 않는다.
- **비핵심이다.** 최소 구현까지만 한다. 음량·지연 측정이나 튜닝은 하지 않는다.
- **스피커·GPIO가 없거나 재생에 실패해도 응급 흐름은 절대 막히지 않는다.** 로그만 남긴다.
- 서버 인터페이스(heartbeat·events)는 **바꾸지 않는다.** `/tb3/speech`는 로봇 안 토픽이다.

## 할 일 (순서대로, 단계마다 테스트)

### 1. 새 패키지 `ros2_ws/src/tb3_pi` (ament_python)
Pi4에서 bringup 옆에 띄울 노드만 담는다. 의존성은 `rclpy`, `std_msgs` 뿐이다. Pi에 torch 같은 무거운 것이 깔리지 않게 다른 패키지에 의존하지 않는다.

```
tb3_pi/
  tb3_pi/speech.py        # ROS 무관: 클립 키 → WAV 경로, 재생 명령 만들기
  tb3_pi/led.py           # ROS 무관: LED 백엔드(gpiod / log)
  tb3_pi/speech_node.py   # /tb3/speech 구독 → aplay
  tb3_pi/led_node.py      # /tb3/rec_led 구독 → GPIO
  config/pi_io.yaml
  launch/pi_io.launch.py  # 두 노드를 함께 띄움. 인자: backend:=real|log (기본 real)
  sounds/*.wav            # 자리표시 소리 (아래 3번)
  test/test_speech.py, test/test_led.py
```

### 2. 음성: `speech.py` + `speech_node.py`
- **토픽 내용은 클립 키**로 바꾼다. 예: `med_reminder`, `dispatch_notice`. 문구를 그대로 보내면 녹음 파일과 짝을 맞추기 어렵기 때문이다.
- `config/pi_io.yaml`의 `clips`에 키별로 `file`과 `text`를 둔다. `text`는 로그용이다.
  - `med_reminder`: 약 드실 시간입니다
  - `dispatch_notice`: 안심 로봇이 확인하러 갑니다
- 모르는 키가 오면 재생하지 않고 경고 로그만 남긴다. 파일이 없을 때도 같다.
- 재생은 `subprocess.Popen(['aplay', '-q', (-D 장치), 파일])`로 한다. 노드를 막지 않는다.
  - 재생 중에 새 키가 오면 재생 중인 것을 끊고 새 것을 재생한다(최신 우선). 큐는 두지 않는다.
- 설정값:
  - `audio_device`: 빈 값이면 기본 장치, 예 `plughw:1,0`
  - `player`: `aplay` 또는 `log`. `log`는 재생하지 않고 "재생했다고 치는" 로그만 남긴다. 시뮬·노트북용이다.
- `aplay`가 없거나 실패하면 경고 로그 한 번만 남긴다. 노드는 계속 돈다.
- 테스트 대상은 키 해석(있음·모름·파일 없음), 명령 인자 구성(장치 있음·없음), 최신 우선 규칙이다. 재생기는 가짜로 주입한다.

### 3. 자리표시 소리 `sounds/`
- 실제 녹음은 터틀봇 담당이 나중에 한다. 우선 키마다 짧은 소리를 만들어 흐름이 끝까지 돌게 한다.
  - 파일: `med_reminder.wav`, `dispatch_notice.wav`
  - 형식: 22050Hz, mono, 16bit, 1초 정도
  - 키마다 음 높이를 다르게 한다. 파이썬 표준 `wave` 모듈로 만든다.
- 만드는 스크립트는 `tools/make_placeholder_sounds.py`로 둔다. 같은 파일 이름으로 녹음본을 덮어쓰면 교체가 끝나게 한다.
- `setup.py` `data_files`에 `sounds`와 `config`를 넣는다.

### 4. 녹화 LED: `led.py` + `led_node.py`
- `/tb3/rec_led`를 **transient_local + reliable QoS**로 구독한다. `robot_node`가 latched로 내므로 QoS를 맞춰야 늦게 떠도 마지막 값을 받는다.
- 백엔드는 둘이다.
  - `gpiod`(실물): Ubuntu 22.04의 `python3-libgpiod` v1 API를 쓴다(`gpiod.Chip('gpiochip0')`, `get_line(pin)`, `request(consumer=..., type=gpiod.LINE_REQ_DIR_OUT, default_vals=[0])`, `set_value`). v2 API면 시작할 때 알아보기 쉬운 오류를 낸다.
  - `log`: 켬·끔 로그만 남긴다.
- 설정값:
  - `led_pin: 18`(BCM 번호)
  - `led_active_high: true`
- 노드가 시작할 때와 끝날 때(Ctrl-C, 종료 신호) 반드시 끈다. 값이 바뀔 때만 GPIO에 쓰고 로그를 남긴다.
- GPIO를 열지 못하면(권한·라이브러리 없음) 오류 로그를 남기고 `log` 백엔드로 내려가 계속 돈다.
- 테스트 대상은 가짜 백엔드로 본 켬·끔 전이(같은 값 반복은 무시), active_low 반전, 종료 시 끄기, 실패 시 `log`로 내려가기다.
- 배선은 문서에만 적는다. GPIO18(핀 12) → 330Ω → LED 긴 다리, 짧은 다리 → GND(핀 14). LED 하나라 MOSFET은 필요 없다.

### 5. 로봇 코어 쪽 (`tb3_core`): 키 발행 + 출동 고지
- 복약:
  - `medication.py`의 `MedConfig.voice_text`를 `voice_clip: str = 'med_reminder'`로 바꾼다.
  - `('say', 키)`를 낸다. `robot.yaml`의 `med_voice_text`도 `med_voice_clip: med_reminder`로 바꾼다.
  - 로그 문구는 키를 보여 준다. `test_medication.py`는 kind만 보므로 크게 바뀌지 않을 것이다. 깨지면 맞춘다.
- 출동 고지:
  - `robot_node._start_emergency`에서 source가 `dispatch_notice_sources`(robot.yaml, 기본 `[simulation, activity_alarm]`)에 들면 `/tb3/speech`에 `dispatch_notice`를 낸다.
  - 키 이름도 `dispatch_notice_clip`으로 설정에 둔다.
  - 재시작 이어 가기 경로(`robot_restarted`)에서는 내지 않는다.
- `robot.yaml`의 `speech_topic` 주석을 "음성 클립 키 발행 토픽 (Pi 의 tb3_pi speech_node 가 재생)"으로 고친다.
- 단위 테스트를 추가한다. 출동 고지는 노드 로직이라 테스트가 어려우면, source → 고지 여부를 정하는 작은 순수 함수를 하나 두고 그것만 테스트한다.

### 6. 시뮬 연결
- `tools/sim/demo.sh up`에서 robot 다음에 `$B start pi ros2 launch tb3_pi pi_io.launch.py backend:=log`를 띄운다.
- `tools/sim/demo_scenario.py`:
  - `med` 장면: `/tb3/speech`에 `med_reminder`가 1회 오는지 확인한다.
  - `2A` 장면: `dispatch_notice` 1회, `/tb3/rec_led` True(arrived 뒤) → False(종료 뒤)를 확인한다.
  - `2B` 장면: `dispatch_notice`가 **오지 않는지** 확인한다.
  - pi 노드 로그에서 "재생(log): dispatch_notice" 같은 줄이 보이면 된다.

### 7. 기록
- `step/step6.md` 진행 기록 표에 한 줄 추가한다.
- `step/concept.md` "남은 일"의 "음성 재생"·"녹화 LED GPIO"·"출동 음성 고지"에 취소선을 긋고 `(12/xx 완료)`를 붙인다.
- `step/interface_memo.md` H절 "로봇 쪽 구현 범위"의 출동 음성 고지 문장에 "구현됨"을 적는다. 인터페이스 변경은 없다고 함께 적는다.
- 아래 "실물 점검 목록"을 `step/step6.md` 할 일의 (12/21 HW) 항목으로 옮긴다.

## 실행 방법
- 단위 테스트 (Windows Git Bash):
  - tb3_core: `cd ros2_ws/src/tb3_core && PYTHONPATH=.:../tb3_nav /c/work/SSAFY_FINAL/.venv/Scripts/python -m pytest -q test -p no:cacheprovider` (지금 **141 통과**)
  - tb3_pi: `cd ros2_ws/src/tb3_pi && PYTHONPATH=. /c/work/SSAFY_FINAL/.venv/Scripts/python -m pytest -q test -p no:cacheprovider`
  - 순수 모듈에서 `yaml`·`gpiod`를 import하지 않는다. Windows venv에는 둘 다 없다.
- 린트: `/c/work/SSAFY_FINAL/.venv/Scripts/python -m pyflakes <파일>`
- 빌드 (WSL): `cd ~/ros2_ws && colcon build --symlink-install --packages-select tb3_pi tb3_core`
- 시뮬 (WSL Ubuntu-22.04):
  1. `bash tools/killgz.sh -n`로 남의 Gazebo가 없는지 먼저 확인한다.
  2. `bash tools/sim/demo.sh down; DEMO_GUI=false DEMO_IDLE=dock bash tools/sim/demo.sh up; bash tools/sim/demo.sh scenario dock,med < /dev/null`
  3. 순찰 회귀: `DEMO_GUI=false bash tools/sim/demo.sh up; bash tools/sim/demo.sh scenario 1,2B,2A,check`
  4. 끝나면 `bash tools/sim/demo.sh down`
- Git Bash에서 wsl을 부를 때 `MSYS_NO_PATHCONV=1`이 필요하다.
- **쉘 스크립트를 파이썬으로 고치면 CRLF가 되어 bash가 깨진다** → `sed -i 's/\r$//' 파일`

## 실물 점검 목록 (12/21 HW 시간용, 코드 작성 없이 확인만)
- Pi에 설치:
  - `sudo apt install alsa-utils python3-libgpiod`
  - `tb3_pi`를 Pi의 `~/turtlebot3_ws/src`에 복사해 `colcon build --packages-select tb3_pi`
- 스피커:
  - `aplay -l`로 USB 카드 번호를 찾아 `audio_device`에 적는다.
  - `aplay -D plughw:N,0 med_reminder.wav`가 들리는지 확인하고 `alsamixer`로 음량을 맞춘다.
  - 사용자가 `audio` 그룹에 있는지 확인한다.
- LED:
  - `ls -l /dev/gpiochip0` 권한을 확인한다. 안 되면 `dialout`·`gpio` 그룹이나 udev 규칙으로 푼다.
  - `ros2 topic pub --once /tb3/rec_led std_msgs/Bool "{data: true}"`로 켜지는지 본다. QoS는 transient_local로 맞춘다.
- 실행: `ros2 launch tb3_pi pi_io.launch.py`(bringup 옆). 노트북의 `robot_node`와 같은 `ROS_DOMAIN_ID`인지 확인한다.
- 녹음본: 같은 파일 이름으로 `sounds/`를 덮어쓴다. 형식은 22050Hz mono 16bit WAV.

## 주의
- 데모 영상은 촬영 중 LED가 켜지는 장면이 보여야 의미가 있다. LED 위치는 카메라 근처 바깥쪽으로 둔다(사용자 몫, 코드 무관).
- "괜찮으세요?" 확인 흐름(interface C절, 도전)은 이번 범위가 **아니다.** 다만 클립 키 방식이라 나중에 키(`are_you_ok`)만 더하면 되게 둔다.
- 커밋은 사람이 확인한 뒤에 한다. 토큰·비밀번호는 커밋하지 않는다.

---

# B. 검토 요청: CLAUDE.md "머리가 카메라 쪽이면 고정 시점 0%" 문장 (코드·문서 수정 금지)

**agy는 의견만 쓴다.** CLAUDE.md는 터틀봇 담당이 승인한 뒤에 고친다. 검토 결과는 이 문서 맨 아래 "검토 의견" 절에 적는다.

## 지금 CLAUDE.md 문장
1. "피지컬 AI 컨셉" 절: "고정 카메라는 각도 때문에 놓치는 경우를 로봇이 움직여 해결한다는 것을 실측 숫자로 보여 준다(**예: 머리가 카메라 쪽인 누운 자세는 고정 시점 0%**)."
2. "비전" 절 낙상 필터 끝: "**머리·발이 카메라 쪽인 자세는 어떤 모델도 못 잡거나 '서 있음'으로 오판** → 로봇이 시점을 바꿔 해결(능동 인지)."

## 어긋나는 자료
| 측정 | 결과 | 출처 |
|---|---|---|
| 12/12 마네킹 175mm 웹캠(내려다보는 각도) | 머리 쪽: 모든 조합 확정 0%. 발 쪽: conf 0.86 '서 있음' 오판 | `step/step4.md` 12/12 |
| 12/12 Gazebo | 머리·발 쪽 2/2 sitting 오판 | `step/step4.md`, `step/data/step4_sim_vision.csv` |
| 12/13 시뮬 고정 카메라(높은 곳) P4 | 머리가 카메라 쪽, 트인 바닥: **고정 100%** | `step/design_decisions.md` 1번 |
| **12/14 실인체, 바닥 11cm(로봇 높이), 1.8m** | S1 옆·S2 머리 쪽·S3 발 쪽 × 2회 → **6/6 검출 100%, 누움 확정 약 1.9초** (1명·2회·밝은 방) | `step/data/step4_viewpoint_human.csv` |
| 12/13 시뮬 가림 P2·P3 | 책장 뒤: 고정 0% vs 로봇 약 13초 확인 | `step/design_decisions.md` 1번 |
| **12/14 실인체 가림 S6** | S6A(침대가 상체를 가림): 1회 검출 4%, 1회 84%·conf 0.61·얼굴 없음 → S6B(카메라만 옮김): 2/2 확정, conf 0.86~0.87, 얼굴 확인 | `step/data/step4_viewpoint_occlusion_human.csv` |

`step/design_decisions.md` 1번은 이미 "0%를 핵심 근거로 쓰지 않는다"로 결정했다. CLAUDE.md만 예전 주장을 담고 있다.

## 제안 문장 (검토 대상)
**1번 문장을 바꾼다.**
> 고정 카메라와 인식률로 겨루지 않는다. 로봇이어야 하는 이유는 로봇만 할 수 있는 세 가지다(`step/concept.md` "로봇이어야 하는 이유").
> - P1: 약을 사람 앞까지 옮긴다.
> - P2: 가림을 돌아가 시점과 얼굴을 확보한다.
> - P3: 평소에는 그 방에 렌즈가 없다.
>
> 실측 숫자는 P2(가림)로 보여 준다.
> - 시뮬: 책장 뒤에서 고정 시점 0%, 로봇은 약 13초 만에 확인.
> - 실인체 S6: 침대에 가린 자리에서 검출 4%·84%(얼굴 없음), 카메라를 옮긴 뒤 2/2 확정·얼굴 확인.

**2번 문장을 바꾼다.**
> 머리·발이 카메라 쪽인 자세는 마네킹(12/12)과 Gazebo에서 미발견이거나 sitting·standing 오판이 났다. 실인체를 로봇 높이에서 잰 측정(12/14, 1명·2회)에서는 6/6 검출·누움 확정이었다. '바닥 위인데 자세 불확실'이면 시점을 바꿔 다시 보는 정책은 그대로 둔다. 데모는 마네킹이라 이 실패가 다시 날 수 있다. 다만 이 자세를 고정 시점 실패의 근거로 쓰지 않는다.

## agy에게 묻는 것
1. 제안 문장이 위 자료와 맞는가? 과장이나 빠진 것이 있는가?
2. 실인체 1명·2회·한 거리 표본으로 "재현되지 않음"을 쓰는 수위가 적절한가? 더 약하게 써야 하는가?
3. 데모는 마네킹으로 하므로 머리 쪽 실패가 데모 중에 날 수 있다. 이것을 CLAUDE.md에 남기는 방식이 맞는가? 아니면 `step/` 문서로만 충분한가?
4. 숫자 인용 문제:
   - 시뮬 "고정 0% vs 13초"는 대조군 P1(트인 바닥)에서도 고정 시점이 67%였다. 이 숫자를 가림 근거로 그대로 인용해도 되는가?
   - S6A 2회 중 1회는 결국 누움 확정이었다(얼굴만 없음). "판정이 흔들린다"는 표현이 공정한가?
5. CLAUDE.md나 `step/` 문서에 같은 옛 주장이 남은 곳이 더 있는가? 예: `step/step4.md` 74행 "이 장면이 '고정 카메라 0% → 로봇 이동 후 100%' 시연의 핵심", `step/demo_scenario.md`

## 검토 의견

### 1. 제안 문장과 기존 자료의 정합성 (과장·누락 여부)
- **판단: 큰 틀에서 자료(`concept.md`, `design_decisions.md` 1번, `step4.md`, 두 CSV)와 잘 맞으나, 반론 방어를 위해 두 군데 표현을 더 정밀하게 다듬는 것을 권한다.**
- **1번 제안 문장 보완점**:
  1. **단일 고정 카메라 전제 명시**: `step/concept.md` 132·135행에서 정리했듯 P2(가림 우회)만 단독으로 내세우면 *"카메라를 방·구석마다 여러 대 달면 되지 않나"*라는 반론이 들어온다. *"방당 단일 고정 카메라 대비(다수 설치 시 비용·상시 촬영 거부감 증가, 현행 응급안전안심서비스 댁내 장비는 카메라 없음)"* 전제를 한 줄 함께 적어 두어야 P2와 P3가 유기적으로 연결된다.
  2. **S6A 수치 의미 정확화**: `step/data/step4_viewpoint_occlusion_human.csv` 원본에서 S6A 2회차(`detect_rate=0.84, lying_confirmed=1, median_conf=0.617`)는 검출만 84%인 것이 아니라 **하체 박스 비율로 누움 확정 자체는 났으되 상체·얼굴 키포인트가 가려져 유효 얼굴 사진 확보가 불가능**했던 경우다. `"검출 4%·84%(얼굴 없음)"` 대신 **`"1회 미검출(4%)·1회 하체만으로 저신뢰 확정(84%, conf 0.62, 얼굴 미확보)"`**으로 적으면 원본 데이터와 100% 일치한다.
- **2번 제안 문장 보완점**:
  1. 12/12 웹캠(내려다보는 각도: 머리 쪽 미발견 0%, 발 쪽 `standing`→규칙 보완 후 `unknown`)과 Gazebo(머리·발 쪽 2/2 `sitting` 오판)는 모두 **175mm 마네킹**에서 나온 결과이므로 주어를 `"175mm 마네킹(12/12 웹캠·Gazebo)"`으로 묶어 주면 명확하다.
  2. `step4_viewpoint_human.csv` 4행(S2 머리 쪽 1회차, 팔 접은 자세)은 `detect_rate=1.0`이나 **`lying_rate=0.70`으로 확정 기준(70%) 경계선**이었고 회전 추론(`ccw:34`)이 개입했다. "여유 있게 항상 잘 된다"는 오해를 막기 위해 `lying_rate 0.70~1.0` 범위 또는 표본 제약을 괄호로 유지하는 편이 안전하다.

### 2. 실인체 표본(1명·2회·1.8m)으로 쓰는 표현 수위
- **판단: 제안 문장 2번처럼 측정 조건(`1명·2회·1.8m`)을 명시해 사실만 적는 수위가 적절하며, `"재현되지 않음"`을 일반 명제처럼 단정하는 표현은 피하고 더 약하게 써야 한다.**
- **이유**: 성인 1명·단일 거리(1.8m)·밝은 방·각 2회라는 작은 표본이고, 팔을 접은 S2 1회차가 `lying_rate=0.70` 경계선에 걸렸다. 두꺼운 의복·이불·근접 거리(0.7~1.0m에서 화면 잘림)·어두운 조명에서는 실인체 저시점에서도 자세 불확실이 발생할 수 있다. 따라서 *"실인체에서는 문제가 없다"*가 아니라, **"예비 실측(1명·1.8m·2회)에서 6/6 확정되어 기존 '고정 시점 0%'를 대외 핵심 근거로 쓰기 어렵다는 점을 확인했다"** 수준(기존 과장 주장을 거두는 근거)으로만 한정하는 것이 타당하다.

### 3. 마네킹 머리 쪽 실패 가능성을 `CLAUDE.md`에 남길지 여부
- **판단: `CLAUDE.md`에 남기는 방식에 동의한다. 단, '대외 주장("피지컬 AI 컨셉" 절)'에서는 완전히 빼고 '기술·데모 제약("비전" 절)'에만 남겨 역할을 분리해야 한다.**
- **이유**: `CLAUDE.md`는 코드 수정과 리허설에서 항상 먼저 읽히는 기준 문서다. 여기서 마네킹 정면 오판 사실을 아예 지우면 이후 작업에서 `reposition`(다시 보기) 정책을 불필요한 코드로 오인해 제거하거나, 12/21~23 실물 마네킹 리허설에서 정면 배치 시 지연 원인을 놓칠 수 있다. 제안안처럼 **컨셉 절에서는 가림(P1·P2·P3)만 쓰고, 비전 절에서는 "데모 대상이 175mm 마네킹이라 정면 오판이 날 수 있어 시점 전환 정책을 유지한다(단, 고정 카메라 대비 근거로는 쓰지 않음)"**고 못 박는 구성이 가장 실용적이다.

### 4. 숫자 인용 문제
- **4-1. 시뮬 `"고정 0% vs 로봇 약 13초"` (대조군 P1 고정 카메라 확정 검출률 67% 문제)**:
  - **판단: 인식률 숫자 대결처럼 보이게 단독 인용하면 P1(67%) 때문에 역질문을 부를 수 있으므로, '물리적 차폐(후보 포함 0%)'임을 명시하거나 `step/concept.md` 54행 방식의 문장으로 인용하는 것을 권한다.**
  - **근거**: P1에서 고정 카메라 확정 검출이 67%(후보 ≥0.30은 100%)였던 반면, 책장 뒤 P2·P3는 모델 성능 문제가 아니라 **책장에 시선이 막혀 후보(≥0.30)조차 0%**인 물리적 사각지대다. 발표·문서에서는 *"모델 인식률 비교가 아니라 물리적으로 가려져 보이지 않는 자리(후보 포함 0%)를 로봇이 우회 이동해 약 13초 만에 확인했다"*로 적어야 대조군 67%가 약점이 되지 않는다.
- **4-2. 실인체 S6A에서 `"판정이 흔들린다"`는 표현의 공정성**:
  - **판단: 공정하다. 여기에 `"유효 얼굴 사진 미확보"`까지 나란히 적으면 사실에 더 충실하고 트리아지 논리와도 잘 맞는다.**
  - **근거**: 동일 조건 2회 촬영에서 1회는 미검출(4%, 미확정), 1회는 하체만으로 턱걸이 확정(84%, conf 0.62)이 나왔으므로 실제로 판정 안정성이 크게 흔들렸다. 게다가 두 경우 모두 상체·얼굴이 침대에 가려 관제사 트리아지용 **유효 얼굴 사진(`face_ok`)을 얻을 수 없었고**, 시점을 옮긴 S6B에서는 2/2 모두 검출 100%(conf 0.86~0.87)와 얼굴·몸통 키포인트를 함께 확보했다.

### 5. 같은 옛 주장이 남아 있는 다른 문서 위치
전체 검색(`CLAUDE.md`, `step/*.md`) 결과, 과거 실험 일지(12/12 당시 측정 기록 자체)를 제외하고 현재 기준·결론처럼 읽힐 수 있는 곳은 아래 2곳이다(`CLAUDE.md` 17·54행 외).
1. **`step/step4.md` 74행 ("결과 보고 → 남은 문제 / 다음 스텝에 넘길 것")**:
   - 현재 문장: `"머리·발이 카메라 쪽 누운 자세는 어떤 모델로도 lying 이 안 나옴... 이 장면이 '고정 카메라 0% → 로봇 이동 후 100%' 시연의 핵심"`
   - 같은 문서 43~44행에는 12/14 실인체 측정이 이미 기록되어 있으므로, 74행 끝에 *(12/13 설계 결정 1번·12/14 실인체 측정 이후 대외 시연 핵심 근거는 '가구 뒤 가림 우회'로 전환, 본 항목은 175mm 마네킹 데모 대응 정책으로 유지)*를 덧붙이면 앞뒤 모순이 해소된다.
2. **`step/design_decisions.md` 58행 ("1. 왜 로봇인가 → 결정")**:
   - 현재 문장: `- 0%는 "기성 모델 기준"으로 정직하게 적는다.`
   - 같은 절 87행("읽는 법")에서는 *"P4는 기존 주장을 스스로 반박한다... 그래서 1번 결정대로 0%를 근거로 쓰지 않는다"*고 정리했고 12/14 실인체에서도 기성 모델 그대로 6/6이 잡혔으므로, 58행을 *"마네킹 저시점의 정면 0%는 대외 근거로 쓰지 않는다"*로 맞추면 문서 내부 일관성이 높아진다.
- *(참고)* `step/demo_scenario.md`는 3행(컨셉 전환 안내)과 66행(책장 뒤 가림 근거 자막)이 이미 새 논리로 반영되어 있고, 69행(`선택 장면: 능동 인지 — 머리가 로봇 쪽인 누운 인형`)은 마네킹 회귀·선택 장면 설명이라 그대로 두어도 무방하다. 코드 주석으로는 `ros2_ws/src/tb3_home/launch/spawn_figure.launch.py` 12행에 마네킹 스폰 예시 설명(`단축, 고정 시점으로는 인식 0%`)이 한 줄 남아 있다.

### 다듬은 `CLAUDE.md` 반영용 문장 제안 (승인 후 적용용)
- **1번 ("피지컬 AI 컨셉" 절 교체안)**:
  > 고정 카메라와 단순 인식률로 겨루지 않는다. 로봇이어야 하는 이유는 세 가지다(`step/concept.md` "로봇이어야 하는 이유"): **P1** 약을 사람 앞까지 옮긴다 · **P2** 가구 뒤 가림을 돌아가 시점과 얼굴을 확보한다 · **P3** 평소에는 그 방에 렌즈가 없다(현행 응급안전안심서비스 댁내 장비에는 카메라가 없으며, 방·사각지대마다 상시 카메라를 늘리면 비용과 거부감이 커진다). 실측 근거는 P2(가림)로 제시한다: 시뮬레이션에서 책장 뒤 대상은 구석 고정 카메라에 물리적으로 가려 검출되지 않았으나(후보 포함 0%) 로봇은 우회해 약 13초 만에 확인했고, 실인체 가림 측정(S6, 1명·2회)에서도 침대에 상체가 가린 시점에서는 판정이 흔들리고(검출 4% 미확정 / 84% conf 0.62) 얼굴을 확보하지 못했으나 시점을 옮긴 뒤 2/2 확정(conf 0.86~0.87) 및 얼굴을 확인했다.
- **2번 ("비전" 절 낙상 필터 끝 교체안)**:
  > 머리·발이 카메라 쪽인 누운 자세는 175mm 마네킹 측정(12/12 웹캠·Gazebo)에서 단축으로 인해 미발견이거나 `sitting`·`standing`(`unknown`) 오판이 났고, 실인체 로봇 높이 예비 측정(12/14, 1명·1.8m·2회)에서는 6/6 검출·누움 확정(머리 쪽 1회는 lying 비율 70% 경계)이었다. 데모는 마네킹으로 진행하고 실인체에서도 부분 가림·각도에 따라 자세가 불확실할 수 있으므로 '바닥 위인데 자세 불확실이면 시점을 바꿔 다시 보는' 능동 인지 정책은 그대로 유지하되, 이 자세 자체를 고정 카메라 실패의 대외 근거로는 쓰지 않는다.

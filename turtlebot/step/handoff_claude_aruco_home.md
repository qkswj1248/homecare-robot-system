# Claude CLI 인계: 평평한 벽 HOME + ArUco 마커 + 정면 라이다 도킹 전환 (12/15)

> 작성: agy (터틀봇 담당 지시로 진행하던 작업을 Claude CLI 에 넘김)
> 기준 브랜치: `main` (마지막 커밋 `55bae58` 복약 배달 흐름). **아래 변경은 모두 커밋 전 작업 트리에 있다.**
> 커밋은 사람이 확인한 뒤 한다. `CLAUDE.md` 는 고치지 않는다.

## 0. 한 줄 요약

3면이 막힌 좁은 독 홈과 45° V자 가이드를 없앴다. 대신 거실 아랫벽(평평한 벽)을 HOME 으로 정하고, 벽에 붙인 ArUco 마커(DICT_4X4_50, ID=0, 8cm)와 정면 라이다로 정렬·정차한다.
시뮬에서 정차 4번 연속 성공(재시도 0회, 벽 충돌 0회)을 확인했다. Gazebo 실제 위치 기준으로 마커 중심선 옆 오차는 **±1cm 이내**다.
**남은 일**: ① 정차 중 방향 유지 보정(마지막에 추가, 시뮬 검증 전) 검증 ② 문서 2개 갱신.

---

## 1. 왜 바꿨나

- 시뮬에서 독 진입 중 홈 벽에 부딪히는 일이 반복됐다. 맵 위치 오차(5~10cm)가 홈 입구 여유보다 커서 실패율이 높았다.
- ArUco 마커를 쓰면 카메라 한 대로 몸통 중심의 옆 오차를 mm 수준으로 잴 수 있다. 평평한 벽이라 저장 맵(`home-01.pgm`)과 월드가 그대로 맞는다.
- 기구물(독)이 필요 없다. 실물은 A4 인쇄 마커 한 장이면 된다(`step/img/aruco_home_id0.png`).

## 2. 동작 방식

```mermaid
flowchart LR
  A["to_front: NAV2 로 dock.front (-0.40, -0.38, -90°)"] --> B["align: 카메라 구독 시작, 마커 방향(없으면 맵 yaw)으로 제자리 회전"]
  B --> C["entering: 0.04m/s 직진. 라이다 벽 수직각 + ArUco 옆 오차로 조향"]
  C -->|"라이다 정면 < 0.18m 2프레임"| D["docked: 카메라 구독 즉시 해제, 라이다로 방향 유지"]
  D -->|"출동·배달 명령"| E["leaving: 직선 후진 0.38m"]
```

- **카메라는 align·entering 동안만 구독한다**(`_set_dock_camera`). 정차·이탈하는 순간 바로 해제한다. 사생활 원칙(평소 대기 중에는 렌즈가 벽을 봄)을 지키기 위해서다.
- **조향 공식**(`marker_lateral_offset`): `lat = forward·sin(heading_err) − left·cos(heading_err)`
  - `heading_err` 는 정면 라이다 직선 맞춤(`front_wall_angle`, 정밀도 ±0.2°)으로 구한다.
  - `forward`·`left` 는 ArUco `solvePnP` 결과로 구한다. Waffle 카메라는 몸통 중심보다 오른쪽 4.7cm, 앞 6.9cm 에 있어서 그만큼 보정한다(`cam_x=0.069, cam_y=-0.047`).
  - `solvePnP` 법선 각도는 정면 근처에서 떨려서 쓰지 않는다. 방향은 라이다로 정한다.
- 마커까지 0.24m(`dock_aruco_min_dist`)보다 가까우면 마커가 화면 왼쪽에서 잘린다. 그때부터는 맞춰 둔 벽 수직 축으로 직진해 마무리한다.
- 정차 위치에서 base_footprint 는 벽에서 약 0.12m 떨어진다(라이다는 몸통 중심보다 6.4cm 뒤에 있다). 앞범퍼·카메라는 벽에서 약 4.7cm 떨어진다.

## 3. 변경 파일 (이번 작업분)

| 파일 | 내용 |
|---|---|
| [aruco.py](../ros2_ws/src/tb3_core/tb3_core/aruco.py) (신규) | `ArucoHomeDetector`: OpenCV 4.5~5.x 호환, `SOLVEPNP_IPPE_SQUARE`, 카메라 편심 보정. ROS 와 무관한 순수 파이썬 |
| [dock.py](../ros2_ws/src/tb3_core/tb3_core/dock.py) | `front_wall_angle()`(정면 ±15° 직선 맞춤, RMS 0.03m 넘으면 None), `marker_lateral_offset()` 추가. ⚠ 이 파일은 CRLF 다(원래 그랬음) |
| [robot_node.py](../ros2_ws/src/tb3_core/tb3_core/robot_node.py) | ArUco 검출기 연결, 카메라 동적 구독, align/`_dock_steer` 하이브리드 조향, 정차 로그(마커 편차·벽 수직 오차), **정차 중 방향 유지(미검증)**, 시작 위치 판정에 옆 오차 ≤0.25m 조건 추가 |
| [robot.yaml](../ros2_ws/src/tb3_core/config/robot.yaml) | `dock_*` 값 갱신·추가(아래 4절) |
| [gen_world.py](../ros2_ws/src/tb3_home/tb3_home/gen_world.py) → [home_01.world](../ros2_ws/src/tb3_home/worlds/home_01.world) | 독 홈·V자 제거 후 평평한 아랫벽 복원. 충돌체 없는 `aruco_home` 링크: 12cm 흰 판(emissive 0.35) 위에 6×6 검정 셀 박스. 셀 격자는 OpenCV `generateImageMarker(ID0, 6px)` 와 일치함을 확인했다. world 파일은 BOM 없는 LF |
| [home-01_rooms.yaml](../ros2_ws/src/tb3_home/maps/home-01_rooms.yaml) | `living` 을 직사각형으로 복원, `dock.front: [-0.40, -0.38, -1.5708]` |
| [test_aruco.py](../ros2_ws/src/tb3_core/test/test_aruco.py) (신규), [test_dock.py](../ros2_ws/src/tb3_core/test/test_dock.py) | 원근 투영 합성 영상으로 검출 위치 확인, 벽 각도·옆 오차 시험 |
| [make_aruco_marker.py](../tools/make_aruco_marker.py) (신규) → [aruco_home_id0.png](img/aruco_home_id0.png) | 실물용 300DPI A4 인쇄본(12cm 판 / 8cm 마커). **인쇄 후 검은 외곽이 정확히 8.0cm 인지 자로 잴 것** |
| [demo_scenario.py](../tools/sim/demo_scenario.py) | 자막 "독" → "HOME", 복귀 때 pose 출력 |
| [aruco_home_sim.txt](data/aruco_home_sim.txt) (신규) | 4절 통합 시뮬 결과 로그 |

> 같은 작업 트리에 **앞 작업(음성·녹화 LED, `step/handoff_agy_speech_led.md`)의 미커밋 변경**도 섞여 있다.
> 해당 파일: `ros2_ws/src/tb3_pi/`, `lights.py`, `medication.py`, `test_lights.py`, `test_medication.py`, `demo.sh`, `step6.md`, `interface_memo.md`, `concept.md` 일부, `tools/make_placeholder_sounds.py`, `step/data/speech_led_*.txt`.
> 커밋을 나눌 때 참고한다.
> `Team4.zip` 삭제, `auto.crt/key`, `figure_3d/*`, `ref/`, `CLAUDE.md` 는 이번 작업과 무관하니 건드리지 않는다.

## 4. 주요 설정값 (`robot.yaml`)

| 키 | 값 | 이유 |
|---|---|---|
| `dock_stop_dist` | 0.18 | 라이다 정면 거리. 앞범퍼~벽 약 4.7cm |
| `dock_min_forward` / `dock_max_forward` | 0.15 / 0.75 | dock.front 에서 약 0.43m 전진 |
| `dock_timeout` | 35.0 | |
| `dock_undock_dist` / `dock_undock_timeout` | 0.38 / 12.0 | 벽 앞(y≈-0.81)에서 costmap 빈 구역까지 후진 |
| `dock_heading_gain` / `dock_line_gain` | 2.5 / 5.0 | |
| `dock_aruco_min_dist` | 0.24 | 이보다 가까우면 카메라 편심 때문에 마커 왼쪽이 잘림 |
| `dock_aruco_stale_sec` | 0.45 | |
| `dock_wall_sector_deg` | 30.0 | |
| `dock_hold_tol` | 0.06 | **신규·미검증**. 정차 중 이 값(약 3.4°)을 넘으면 제자리 보정 |

## 5. 검증 결과

### 완료
- `pyflakes`: 경고 0건(`aruco.py`, `dock.py`, `robot_node.py`, 시험 파일, `gen_world.py`, `make_aruco_marker.py`, `demo_scenario.py`).
- 단위 시험(Windows `.venv`): `tb3_core` + `tb3_pi` **155 passed**. `tb3_nav`(WSL): **9 passed**.
  - 이 단위 시험은 정차 중 방향 유지를 넣기 **전**에 돌렸다. 그 뒤 고친 곳은 `robot_node.py` 한 곳이고 단위 시험 대상이 아니며, `pyflakes` 는 다시 통과했다.
- WSL Gazebo 통합 시뮬(`DEMO_GUI=false DEMO_IDLE=dock`, `scenario dock,med`): `=== 결과 {'dock': True, 'med': True}`
  - HOME 정차 4번 모두 `ArUco=O`, 재시도 0회. 로그상 마커 편차 -3.8 / +0.0 / +1.0 / -1.7cm.
- Gazebo 실제 위치 측정(별도 실행 3번). `/odom` 을 썼다. gazebo_ros_diff_drive 의 odometry_source 기본값은 WORLD 이고 로봇이 (0,0)에서 출발하므로 맵 좌표와 같다.

| 회차 | 로그 마커 편차 | 실제 x (마커 x=-0.40) | **실제 옆 오차** | 벽면까지 | AMCL x |
|---|---|---|---|---|---|
| 1 | -2.0cm | -0.410 | **-1.0cm** | 0.122m | -0.371 |
| 2 | -0.3cm | -0.405 | **-0.5cm** | 0.120m | -0.375 |
| 3 | +0.6cm | -0.396 | **+0.4cm** | 0.111m | -0.343 |

→ 약 투입구 허용치 ±6.5cm 안에 충분히 들어온다. heartbeat pose 가 3~5cm 어긋나 보이는 것은 **AMCL 추정 오차**이고, 정렬 자체는 정확하다.

### 발견된 문제 → 조치는 했으나 검증 전
- 정차 3초 뒤 실제 yaw 가 -1.305 / -1.862 / -1.839rad 였다. 벽 수직 방향(-1.571)에서 **±15°** 벗어난 값이다.
  - 시뮬 로봇은 정지 명령 뒤에도 천천히 돈다(기존에 알려진 현상). 15° 돌면 앞 모서리와 벽 사이가 약 1.3cm 로 좁아진다.
  - 진입이 비뚤게 끝난 것인지, 정차 뒤 드리프트인지는 아직 모른다.
- 조치 (`robot_node.py` `_dock_tick` 의 docked 분기):
  1. 정차 로그에 `벽 수직 오차 ±x.xxxrad` 를 추가했다. 진입이 비뚤게 끝났는지는 이 값으로 구분한다.
  2. 정차 중 라이다 `front_wall_angle` 오차가 `dock_hold_tol` 을 넘으면 `align_w` 로 제자리에서 수직 쪽으로 돌린다. 이때 `[독] 정차 중 벽 수직 오차 … → 제자리 보정` 을 한 번 로그로 남긴다. 들어오면 0 속도를 보낸다. 카메라는 쓰지 않는다.
- **이 수정은 WSL 시뮬 실행 권한을 받지 못해 검증하지 못했다.**

## 6. Claude CLI 가 할 일

### 6-1. 정차 중 방향 유지 검증 (최우선)
WSL 에서 실행한다. Gazebo 가 이미 떠 있으면 먼저 `bash tools/killgz.sh -n` 으로 확인하고, 사용자 세션이면 끄지 않는다.
```bash
cd /mnt/c/work/SSAFY_FINAL
bash tools/killgz.sh -n
DEMO_GUI=false DEMO_IDLE=dock bash tools/sim/demo.sh up
# 정차 뒤 3초, 18초 시점의 실제 자세
ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose
grep -E "HOME 정차|정차 중 벽 수직" ~/tb3_sim_out/ros_logs/robot.log
bash tools/sim/demo.sh scenario dock,med < /dev/null   # 회귀: {'dock': True, 'med': True}
bash tools/sim/demo.sh down; bash tools/killgz.sh -n
```
- agy 가 쓰던 스크립트가 있다: `C:\Users\user\.gemini\antigravity-cli\brain\fa53cd9a-588c-4520-9595-277964e4811b\scratch\dock_truth.sh`, `odom_truth.py`. HOME 3번 정차 × (정차 3초 뒤 / 18초 뒤) 실제 위치를 잰다. 필요하면 `tools/sim/` 로 옮겨 써도 된다.
- **합격 기준**
  - 정차 18초 뒤 실제 yaw 가 -1.571 ± 0.06rad
  - 옆 오차 ±2cm
  - 보정 회전 중 정면 거리가 `dock_stop_dist + stall_ok_margin + dock_left_margin`(0.33m)을 넘지 않을 것. 넘으면 "독에서 벗어남"으로 판정돼 다시 들어간다.
  - 회귀 시나리오 `{'dock': True, 'med': True}`
- **보정이 계속 반복(진동)될 때**: `dock_align_min_w`(0.15rad/s)가 0.2초 tick 에 비해 크다. 정차 중에만 쓸 작은 최소 속도를 따로 두거나 히스테리시스를 둔다(멈춤 0.03 / 시작 0.06).
- **"벽 수직 오차" 가 정차 순간부터 큰 경우**: 진입 마지막 0.24m 직진 구간의 방향 유지가 원인이다. `_dock_steer` 의 벽 각도 갱신 조건(`< 0.45`)과 `dock_heading_gain` 을 본다.
- 결과를 `step/data/aruco_home_sim.txt` 에 덧붙인다.

### 6-2. 문서 갱신
- [concept.md](concept.md)
  - "아레나 배치"의 독 설명을 평평한 벽 HOME + ArUco 마커(인쇄본 `step/img/aruco_home_id0.png`, 바닥에서 마커 중심 12cm) + 정면 라이다 정차로 바꾼다.
  - "남은 일"의 독 홈/V자 가이드 항목도 같이 갱신한다.
  - 12/21 실물 확인 항목을 추가한다: Dobot 팔이 벽 앞 트레이(로봇 위)까지 닿는지, 실물 카메라 장착 위치(`camera_x/y`) 실측, 마커 인쇄 크기 실측, `dock.front` 실측.
- [step5.md](step5.md) 진행 기록 표에 12/15 행을 추가한다: 3면 독 → 평평한 벽 HOME + ArUco + 라이다 전환, 시뮬 4/4 정차, 실제 옆 오차 ±1cm, 단위 시험 155 + 9, 정차 중 방향 유지 결과.

### 6-3. 실물(12/21) 전에 알아 둘 것
- 실물 Pi 카메라는 `stream_topic: /camera/image_raw/compressed`, `stream_msg_type: compressed` 로 바꾸면 도킹 카메라 구독도 그 설정을 따라간다.
- `CameraInfo` K 가 없으면 `camera_hfov` 로 핀홀 K 를 만든다. 실물은 캘리브레이션 K 를 쓰는 것이 좋다.
- 시뮬 waffle 의 hfov 는 1.03rad 인데 robot.yaml 은 0.942 다. 시뮬에서는 `/camera/camera_info` K 가 들어와서 영향이 없다.
- 마커는 카메라 높이(약 0.11~0.12m)에 붙인다. 너무 높으면 근거리에서 화면 위로 잘린다.

## 7. 지켜야 할 것 (CLAUDE.md 요지)

- 응답·주석·문서는 **한국어**로 쓴다. 팀원 실명은 쓰지 않는다(`터틀봇 담당` / `서버·약품 담당`).
- 판단 로직은 ROS 와 무관한 순수 모듈(`dock.py`, `aruco.py`)에 두고 pytest 로 시험한다. `robot_node.py` 는 실행만 한다.
- 조정값은 `robot.yaml` / `home-01_rooms.yaml` 에 두고 코드에 숫자를 박지 않는다. `token: dev-token` 은 그대로 둔다.
- **커밋하지 않는다**(사람이 확인한 뒤 커밋). `CLAUDE.md` 는 수정하지 않는다.
- 시험 명령
  - Windows: `$env:PYTHONPATH="ros2_ws/src/tb3_core;ros2_ws/src/tb3_nav;ros2_ws/src/tb3_pi"; .venv\Scripts\python.exe -m pytest -q ros2_ws/src/tb3_core/test ros2_ws/src/tb3_pi/test -p no:cacheprovider`
  - WSL: `PYTHONPATH=ros2_ws/src/tb3_nav python3 -m pytest -q ros2_ws/src/tb3_nav/test`
  - `tb3_nav` 는 `yaml` 이 필요해서 WSL 에서만 돈다.
- `.sh` 파일은 LF 를 유지한다(CRLF 면 WSL 에서 깨짐). `home_01.world` 는 `gen_world.py` 로만 다시 만들고, BOM 없는 LF 로 저장한다.

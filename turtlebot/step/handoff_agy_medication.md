# agy 인계: 복약 배달 흐름 (12/14 작성)

이 문서 하나로 작업을 시작할 수 있게 썼다. 먼저 `CLAUDE.md`, `step/concept.md`("복약 배달" 절), `step/interface_memo.md` G절 "독과 복약"을 읽는다.

## 규칙 (CLAUDE.md 요약)
- 설명·주석은 한국어. 문서·주석에 팀원 실명 금지(역할명: 터틀봇 담당 / 서버·약품 담당).
- 값은 코드에 박지 않고 `ros2_ws/src/tb3_core/config/robot.yaml` 또는 rooms 파일(`ros2_ws/src/tb3_home/maps/home-01_rooms.yaml`)로.
- 판단은 ROS 무관 순수 파이썬 모듈 + pytest(예: `tb3_core/dock.py`, `tb3_core/emergency.py`), 노드(`robot_node.py`)는 실행만.
- 인터페이스는 최소 변경. 바꾸면 `step/interface_memo.md`에 **바꾼 이유**를 적는다. 아래 필드는 이미 정해졌으니 그대로 쓴다.
- 커밋은 사람이 확인한 뒤. 토큰·비밀번호는 커밋하지 않는다(robot.yaml 은 dev-token 그대로).

## 할 일 (순서대로, 단계마다 테스트)
1. **순수 모듈 `tb3_core/medication.py` + `test/test_medication.py`**
   - 상태기계: 접수 → 독 이탈 → 할머니 자리 0.7m 앞으로 이동 → 사람 보이면 음성 재생(지금은 노드가 로그·토픽만, 음성 모듈은 아직 없음) → `delivered` → 15초 대기 → 독 복귀.
   - 사람이 안 보이면 제자리 360° 한 번 → 그래도 없으면 `person_not_seen` → 복귀(응급 아님).
   - `delivering` 중 응급 인터럽트·주행 실패 → `aborted`. `delivered` 뒤에는 응급이 나도 덮어쓰지 않는다.
   - 입력: 시간, nav_state, 사람 관찰(detected), 회전 끝 여부. 출력: 행동 목록(go_to / spin / stop / say / done). `emergency.py`의 `EmergencyFlow.step()` 모양을 따라 하면 된다.
2. **heartbeat `medication` 필드** (`tb3_core/heartbeat.py`): `null` 또는 `{"command_id": ..., "state": ...}`, 마지막 값을 다음 배달까지 계속 싣는다. `test/test_heartbeat.py`의 `REQUIRED` 목록에 추가.
3. **명령 `deliver_medication`** (`robot_node.py`, `_cmd_check_resident` 옆): `command_result`는 접수 즉시. `docked`가 아니면 `failed`(`not_docked`), 응급 중이면 기존 `_command_guard`가 `busy_emergency`. 접수하면 `_leave_dock(now, after=...)`로 독에서 나온 뒤 흐름 시작. 끝나면 mode=idle → 기존 `_go_dock`이 독으로 데려감.
   - 할머니 자리 좌표는 rooms 파일에 새 키 `med_spot: [x, y]`(거실 왼쪽 위 구석, 예 `[-0.6, 0.6]`; 0.7m 앞 접근점은 기존 `geometry.approach_candidates` 재사용).
   - 배달 중 mode 값: 인터페이스에 새 mode 를 만들지 말고 `idle` 유지(이유: mode 목록 변경 최소화). 진행은 `medication.state`로 보인다.
   - 배달 중 응급 명령(`simulate_mmwave`, `check_resident`)이 오면 배달을 `aborted`(전달 전) 처리하고 응급으로.
4. **Mock 서버** (`mock_server/mock_server.py`): `/mock/command`로 `deliver_medication` 주입은 이미 될 것(명령 이름 자유). 상태 화면에 `docked`·`medication` 표시만 추가하면 충분.
5. **시뮬 장면** (`tools/sim/demo_scenario.py`): `dock` 장면을 본떠 `med` 장면 추가. `DEMO_IDLE=dock`에서 독 정차 → `deliver_medication` → `medication.state` delivering → delivered(마네킹을 선 자세로 med_spot 에 세움, `spawn('standing', x, y, yaw)`) → 15초 → 독 재정차. 사람 없는 경우 `person_not_seen`도 한 번.
6. 기록: `step/step5.md` 진행 기록 표에 한 줄, `step/concept.md` "남은 일"에서 복약 배달에 취소선, `interface_memo.md` 해당 행에 "로봇 쪽 구현됨".

## 실행 방법
- 단위 테스트 (Windows Git Bash):
  `cd ros2_ws/src/tb3_core && PYTHONPATH=.:../tb3_nav /c/work/SSAFY_FINAL/.venv/Scripts/python -m pytest -q test -p no:cacheprovider` (지금 131 통과)
- 린트: `/c/work/SSAFY_FINAL/.venv/Scripts/python -m pyflakes <파일>`
- 시뮬(WSL Ubuntu-22.04, 약 5~10분):
  `bash tools/killgz.sh -n` 로 남의 Gazebo 없는지 먼저 확인 →
  `bash tools/sim/demo.sh down; DEMO_GUI=false DEMO_IDLE=dock bash tools/sim/demo.sh up; bash tools/sim/demo.sh scenario dock,med < /dev/null` →
  끝나면 `bash tools/sim/demo.sh down`. 순찰 회귀: `DEMO_GUI=false bash tools/sim/demo.sh up; bash tools/sim/demo.sh scenario 1,2B,2A,check`.
- Git Bash 에서 wsl 부를 때 `MSYS_NO_PATHCONV=1` 필요. **쉘 스크립트를 파이썬으로 고치면 CRLF 가 되어 bash 가 깨진다** → `sed -i 's/\r$//' 파일`.

## 주의 (12/14 독 작업에서 배운 것)
- 시뮬 로봇은 회전 명령 0이어도 돈다. AMCL 위치는 시뮬에서 5~10cm 어긋난다.
- 독 이탈은 `self._leave_dock(now, after=콜백)`, 독 상태는 `self.dock_phase`, 정차 여부는 `self.docked`.
- 같은 자리 응급 해제 뒤 60초 무시(sim_overrides) 때문에 장면 사이 대기가 필요할 수 있다.

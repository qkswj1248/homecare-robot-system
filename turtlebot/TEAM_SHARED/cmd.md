# 터틀봇 시연 명령어 모음

WSL Ubuntu 22.04 · ROS 2 Humble · Gazebo · 로컬 Mock 서버 기준입니다. 새 터미널마다 저장소 루트로 이동합니다. Ubuntu에 직접 설치했다면 실제 저장소 경로를 사용하세요.

```bash
cd /mnt/c/work/SSAFY_FINAL
```

## 1. 시연 시작

**터미널 1**에서 트레이 장착 모델과 HOME 대기 모드를 시작합니다.

> `up`은 기존 Gazebo·ROS 프로세스를 정리하고 이전 시연 로그와 미전송 큐를 삭제합니다. 보관할 자료가 있으면 먼저 백업하세요. 장면을 바꿀 때는 `up`을 다시 실행할 필요가 없습니다.

```bash
DEMO_TRAY=1 DEMO_IDLE=dock DEMO_GUI=true bash tools/sim/demo.sh up
```

**터미널 2**에서 전체 시연을 실행합니다. HOME 정차가 끝나면 첫 장면이 시작됩니다. 장면 사이에는 안내에 따라 Enter를 누릅니다.

```bash
bash tools/sim/demo.sh scenario med,wake_bed,wake_floor,occluded
```

### 장면별 재촬영

아래에서 원하는 **한 줄만** 실행합니다.

| 장면 | 명령어 | 확인할 동작 |
|---|---|---|
| 1. 복약 배달 | `bash tools/sim/demo.sh scenario med` | 전달 성공과 사람 미발견을 차례로 시험 |
| 2-A. 기상 지연 · 침대 | `bash tools/sim/demo.sh scenario wake_bed` | 사진 1장, 응급 격상·영상 송출 없음 |
| 2-B. 기상 지연 · 바닥 | `bash tools/sim/demo.sh scenario wake_floor` | 바닥 누움 확인, 영상 송출, 응급 격상 |
| 3. 책장 뒤 낙상자 | `bash tools/sim/demo.sh scenario occluded` | 첫 시야에서 가림 → 다른 위치에서 발견 → 사진·영상 전송 |
| 가림 없는 좌표 출동 | `bash tools/sim/demo.sh scenario dock` | HOME 이탈·출동·재정차 확인 |

- **침대**는 판정 후 Enter로 해제합니다.
- **바닥**은 영상 확인 후 `해제` 또는 `end`를 입력하고 Enter를 누릅니다. 빈 Enter는 현장을 유지합니다.
- **책장 뒤**는 배치 후 Enter로 출동하고, 영상 확인 후 해제 안내에서 Enter를 누릅니다. 별도 mmWave 명령은 필요 없습니다.
- 같은 자리에서 다시 촬영할 때는 응급 해제 후 60초 이상 기다리세요.

## 2. Mock 서버 실시간 로그

**터미널 3**에서 최근 30줄부터 새 로그를 계속 봅니다. `Ctrl+C`는 로그 조회만 종료합니다.

```bash
tail -n 30 -F "${TB3_SIM_OUT:-$HOME/tb3_sim_out}/ros_logs/mock.log"
```

명령·복약·응급 이벤트·사진만 보려면 아래 명령을 대신 사용합니다.

```bash
tail -n 50 -F "${TB3_SIM_OUT:-$HOME/tb3_sim_out}/ros_logs/mock.log" | grep --line-buffered -E 'EVENT|명령|복약|CAPTURE|사진'
```

책장 뒤 장면에서는 첫 `arrived`에서 영상 송출이 시작되고, 위치를 바꾸면 `arrived`가 다시 들어옵니다. `person_found` 뒤에 `assessment_updated`의 **`severity=emergency`**까지 확인하세요. 자세만 갱신돼도 같은 이벤트가 들어올 수 있습니다.

## 3. 서버 수신 데이터 조회

기본 Mock 서버 주소는 `http://127.0.0.1:8080`입니다. 아래 API는 로컬 시뮬레이션용입니다.

```bash
# 현재 상태, 마지막 heartbeat, 명령 처리 결과
curl -fsS http://127.0.0.1:8080/mock/status | python3 -m json.tool --no-ensure-ascii

# 응급 이벤트 전체
curl -fsS http://127.0.0.1:8080/mock/events | python3 -m json.tool --no-ensure-ascii

# 수신 사진 메타데이터와 파일 크기
curl -fsS http://127.0.0.1:8080/mock/captures | python3 -m json.tool --no-ensure-ascii
```

## 4. 로봇 판단과 실시간 영상

**터미널 4**에서 로봇의 판단 로그를 확인합니다.

```bash
bash tools/sim/demo.sh log
```

송출 중인 영상 주소를 확인하려면 다음 명령을 실행하고 출력된 주소를 브라우저에서 엽니다. 응급 해제 후에는 송출이 종료됩니다.

```bash
bash tools/sim/demo.sh watch
```

영상이 안 보이면 비전 노드와 MediaMTX 로그를 함께 확인합니다.

```bash
tail -n 20 -F "${TB3_SIM_OUT:-$HOME/tb3_sim_out}"/ros_logs/{vision,mtx}.log
```

## 5. 수동 해제와 종료

정상 시연에서는 터미널 2의 안내를 따릅니다. 중단된 시연을 정리할 때는 필요한 명령만 실행하세요.

```bash
# 진행 중인 응급 상황 수동 해제
bash tools/sim/demo.sh end

# 남은 인형 제거
bash tools/sim/demo.sh clear

# 시뮬레이션 전체 종료
bash tools/sim/demo.sh down
```

최근 실행 결과는 `~/tb3_sim_out/demo_scenario.txt`, 가림 장면의 관찰 화면과 이벤트는 `~/tb3_sim_out/occluded/<시각>/`에 저장됩니다. `TB3_SIM_OUT`을 지정했다면 해당 폴더를 확인하세요.

[시연 진행표와 실제 관찰 화면](../step/demo_scenario.md) · [서버 연동 인계 문서](handoff-server.md)

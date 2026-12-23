# 서버 인계: 인터페이스 정의서 이후 바뀐 로봇 인터페이스 (터틀봇 담당 → 서버·약품 담당, 12/15)

## 이 문서를 읽는 법

이 문서에서 말하는 두 문서는 아래와 같습니다. 둘 다 `TEAM_SHARED/refs/`에 있습니다.

| 이 문서에서 부르는 이름 | 파일 |
|--------|--------|
| **인터페이스 정의서** | `02-기술스택_SW구조도_인터페이스_정의표.pdf` |
| **최종 발표자료** | `03-최종PJT.pptx` |

서버는 인터페이스 정의서 3-2절(로봇 ↔ 서버 API) 기준으로 잘 만들어져 있습니다. 문제는 **그 뒤에 로봇 쪽이 바뀐 것**입니다. 12/13에 데모 기획을 바꿨고(평소 HOME에서 대기, 활동 미감지 출동, 복약 배달), 12/14에 사생활 보호 규칙을 정했습니다. 그 때문에 값과 명령이 몇 개 늘었는데, 서버는 이를 아직 모릅니다.

이 문서는 서버 저장소(`homecare-robot-system`, 커밋 `eb2bc88`)의 코드를 직접 읽고, 로봇 코드와 한 줄씩 맞춰 본 결과입니다.

| 절 | 내용 | 누가 |
|--------|--------|--------|
| 1 | 데모가 어떻게 바뀌었나 | 읽기만 |
| 2 | **서버가 꼭 고칠 것 (12/19 연동 전)** | 서버·약품 담당 |
| 3 | 인터페이스 정의서에 없던 새 값 전체 목록 | 서버·약품 담당 (참고표) |
| 4 | 로봇 쪽에서 고칠 것 | 터틀봇 담당 |
| 5 | 이미 맞는 것 | 확인만 |
| 6 | 「서버–터틀봇 연동 안내 및 명세 변경 확인 요청」 질문에 대한 답 | 읽기만 |
| 7 | 12/19 연동 시험 순서 제안 | 같이 |

> 바꾼 이유가 더 궁금하면 이 저장소의 `step/interface_memo.md`(값 하나하나를 바꾼 이유)와 `step/concept.md`(데모 기획을 바꾼 이유)를 보시면 됩니다.

### 이 문서에서 쓰는 말

| 말 | 뜻 |
|--------|--------|
| **HOME** | 로봇이 평소에 서 있는 대기 자리. 거실 벽 앞이고, 벽에 위치 맞춤용 흑백 사각 표식(ArUco 마커)을 붙여 둡니다 |
| **데모 무대** | 강의장 구석에 가방·상자로 벽을 세운 약 3m × 2m 공간. 거실과 침실 두 방 |
| **할머니 자리** | 복약 배달 때 로봇이 찾아가는, 거주자(할머니 역 인형)가 있는 정해진 자리 |
| **mmWave 좌표 출동** | 천장 레이더(mmWave)가 "여기 쓰러진 것 같다"고 좌표를 알려 주면 로봇이 그 자리로 가는 흐름. 데모에서는 관제 화면 버튼(`simulate_mmwave`)이 레이더 대신 좌표를 보냅니다 |
| **순찰 중 카메라 발견** | 로봇이 돌아다니다 카메라로 바닥에 쓰러진 사람을 직접 찾는 흐름 (`source=robot_camera`) |
| **활동 미감지 출동** | "한동안 움직임이 없다"는 알림만 받고, 좌표 없이 방을 차례로 둘러보는 흐름 |
| **시뮬레이션** | 실물 로봇 대신 Gazebo 가상 환경에서 돌린 시험. 실물 로봇은 12/21부터 씁니다 |

---

# 1. 데모가 이렇게 바뀌었습니다

## 평소 운영: 순찰 → HOME 대기

- 인터페이스 정의서와 최종 발표자료에서는 로봇이 평소에 **순찰**했습니다.
- 지금은 평소에 **HOME에서 대기**합니다.
- 대기 중 heartbeat는 `mode=idle`, 새 필드 `docked=true`입니다.
- 응급이 끝나면(`end_emergency`) 순찰이 아니라 **HOME으로 돌아갑니다.**
- HOME에 서 있을 때 카메라는 벽을 봅니다. 그래서 이때의 `person` 값은 방을 관찰한 결과가 아닙니다.

## 녹화할 데모 3장면

| # | 장면 | 서버가 하는 일 |
|--------|--------|--------|
| 1 | **복약 배달**: HOME에 선 로봇의 트레이에 약을 싣기 → 로봇이 할머니 자리로 → 음성 안내 → 15초 대기 → HOME 복귀 | `docked=true` 확인 → 약품 라인이 약을 실음 → `medication_reminder` 명령 |
| 2 | **활동 미감지 출동**: 좌표 없이 출동 → 방을 둘러봄 → 침대 옆 바닥의 사람 발견 → 응급·영상·사진 | 관제 버튼 → `check_resident` 명령 (**새 명령**) |
| 3 | **가려진 낙상자 (mmWave 좌표 출동)**: 고정 좌표 → 상자를 돌아가 확인 → 영상·사진 | 관제 버튼 → `simulate_mmwave` (**고정 좌표 하나만**) |

- 예전 데모의 "순찰 중 카메라 발견" 장면은 녹화하지 않고, 로봇 기능이 깨지지 않았는지 확인하는 내부 시험으로만 남습니다. 이벤트 모양은 그대로라 서버는 지금처럼 받으면 됩니다.

## 데모 무대 좌표 (map 좌표계, 단위 m, 시뮬레이션 기준)

실물 값은 **12/21에 실물 지도를 만든 뒤(SLAM) 다시 드립니다.** 그 전까지 관제 평면도는 아래 값으로 두면 됩니다.

| 이름 | 좌표 범위 | `floorplan.js` 형식 (`x, y` = 왼쪽 아래 모서리, `w, h` = 너비·높이) |
|--------|--------|--------|
| 거실 `living` | x -1.0 ~ 0.8, y -1.0 ~ 1.0 | `{ id: 'living', name: '거실', x: -1.0, y: -1.0, w: 1.8, h: 2.0 }` |
| 침실 `bedroom` | x 0.8 ~ 2.0, y -1.0 ~ 1.0 | `{ id: 'bedroom', name: '침실', x: 0.8, y: -1.0, w: 1.2, h: 2.0 }` |
| 침대 (누워도 되는 구역) | x 1.625 ~ 1.925, y 0.475 ~ 0.925 | `{ name: '침대', x: 1.625, y: 0.475, w: 0.30, h: 0.45 }` |
| HOME (벽에 붙인 마커) | (-0.40, -0.925). 로봇은 그 바로 앞에 벽을 보고 섭니다 | 표시는 선택 |
| 할머니 자리 | (-0.60, 0.60) | 표시는 선택 |
| **mmWave 버튼 좌표** | **(-0.50, 0.50)** | 버튼 고정값 |

- 데모 무대는 거실·침실 **2방**뿐입니다. `kitchen`·`bathroom`은 빼 주세요.
- 바깥 크기는 약 3m × 2m입니다.

---

# 2. 서버가 꼭 고칠 것 (12/19 연동 전)

중요한 순서대로 적었습니다. 2-1 ~ 2-4가 빠지면 데모 장면이 서버에서 막힙니다.

## 2-1. `stream_id`를 `emergency_started` 말고 다른 이벤트에서도 받아 주세요 ★

**지금 서버**: `Incident.java:94`에서 `emergency_started`의 `detail.stream_id`만 읽습니다.

**로봇이 보내는 곳 (12/14 변경)**: 영상은 **바닥에 쓰러진 사람을 확인한 뒤에만** 켭니다. 그래서 `stream_id`가 다음 이벤트의 `detail`에 실립니다.

| 이벤트 | 언제 |
|--------|--------|
| `person_found` (`evidence.surface=floor`) | 둘러보다가 바닥의 사람을 확인했을 때 |
| `arrived` | mmWave 좌표 출동에서 좌표에 도착했을 때 |
| `assessment_updated` (`detail.reason=robot_restarted`) | 응급 중 로봇이 재시작했고, 그 전에 영상이 켜져 있었을 때 |

`emergency_started.detail`은 이제 `null`입니다.

**부탁**: 사고에 속한 **아무 이벤트**의 `detail.stream_id`가 처음 오면 그 값을 사고에 저장해 주세요. 그 전까지 관제 화면은 "영상 없음(탐색 중)"으로 보여 주면 됩니다.

**이유**: 활동 미감지 알림은 오경보가 많습니다. 출동하자마자 영상을 보내면 빈집이나 자는 모습이 관제로 나갑니다. 그래서 "집 안 원본 영상은 바닥에 쓰러진 사람을 확인했을 때만 나간다"로 정했습니다.

## 2-2. 관제 화면에 실시간 영상 플레이어를 붙여 주세요 ★

**지금 서버**: `IncidentDetail.vue:75`가 `stream_id` 글자만 보여 줍니다.

**보는 주소**:

```text
http://<로봇 노트북 IP>:8889/<stream_id>
```

- 로봇 노트북에서 도는 영상 중계 서버(MediaMTX)가 WebRTC로 내보냅니다. 이 주소를 `<iframe>`으로 넣으면 MediaMTX 기본 플레이어가 뜹니다.
- `<로봇 노트북 IP>`는 서버 설정값으로 두세요. 12/19에 알려 드립니다.
- 영상은 `emergency_ended`까지 유지됩니다. 지연은 약 1초입니다.

## 2-3. 활동 미감지 출동: `check_resident` 명령과 `source=activity_alarm` ★

**지금 서버**
- `CommandType.java`에 `check_resident`가 없어서 관제에서 만들 수 없습니다(`UNKNOWN_COMMAND`).
- `RobotEventRequest.java`의 `source` 허용값에 `activity_alarm`이 없어서 400입니다.
- `EventService.validateByType`이 `activity_alarm`에도 `evidence`를 요구해서 400입니다.

**부탁**
1. 명령 `check_resident`를 추가해 주세요. `parameters`는 없습니다(`{}` 또는 null).
2. `source` 허용값에 `activity_alarm`을 추가해 주세요.
3. `emergency_started`의 `evidence` 면제 목록(`mmwave`, `simulation`)에 `activity_alarm`도 넣어 주세요. 출동 시점에는 아직 사람을 보지 않았기 때문입니다.
4. 관제 화면에 "활동 미감지 출동" 버튼을 하나 만들어 주세요.

**로봇이 보내는 흐름**

```text
명령 check_resident → command_result completed (즉시)
emergency_started  source=activity_alarm, severity=suspected, abnormal_type=unresponsive,
                   target=null, evidence=null, detail=null
  ├ 바닥에서 발견  → person_found(surface=floor, detail.stream_id) → assessment_updated(severity=emergency)
  ├ 침대에서 발견  → person_found(surface=furniture), 영상 없음, 사진 1장. 관제가 판단해서 해제
  └ 아무도 없음    → person_not_found, detail={"checked_rooms": ["living", "bedroom"]}
```

- 응급 중이면 `failed(busy_emergency)`입니다.
- 사람을 못 찾아도 로봇은 사고를 스스로 닫지 않습니다. 관제가 `end_emergency`로 닫습니다.

## 2-4. 복약: 약을 싣기 전에 `docked=true`를 확인해 주세요 ★

**명령 이름은 서버의 `medication_reminder`를 그대로 씁니다.** 로봇이 이 이름을 받도록 맞추므로(4-5) 서버 명령 이름은 고칠 필요가 없습니다.

**바뀐 점**: 로봇은 "알림만" 하지 않고, **약을 트레이에 싣고 할머니 자리까지 옮깁니다.** 그래서 약품 라인의 마지막 팔이 HOME에 서 있는 로봇의 트레이에 약을 놓아야 합니다.

**부탁**
1. 약품 작업을 시작하기 전에(또는 마지막으로 싣는 단계 전에) 로봇 heartbeat의 `docked`가 `true`인지 확인해 주세요. `false`면 기다리거나 실패로 표시하면 됩니다.
2. 약을 다 실으면(`prepared`) 지금처럼 `medication_reminder`를 만들면 됩니다.
3. heartbeat의 `medication` 필드로 배달 진행을 보여 주세요(2-5).

**로봇의 응답**
- `command_result`는 **접수 즉시** 보냅니다. 배달은 1분쯤 걸리는데, 그때까지 결과를 미루면 서버가 같은 명령을 계속 다시 싣기 때문입니다.
  - `completed`: 출발함
  - `failed`: `not_docked`(HOME에 없음), `busy_emergency`(응급 중), `no_med_spot`(할머니 자리 설정 없음), `nav2_unavailable`(주행 모듈 없음)
- `parameters`(`job_id`, `medication_id`, `medication_name`, `destination`)는 로그에만 남깁니다. 로봇은 설정된 할머니 자리로 갑니다.
- 배달 중 `mode`는 `idle` 그대로입니다(`patrol`이 아님).

**확인 부탁**: 우리 데모 무대 그림에서는 **Dobot**이 HOME 벽 바깥 테이블에서 로봇 트레이에 약을 놓는 것으로 그렸습니다. 서버 쪽 라인은 `Dobot → 컨베이어 → SO-ARM`입니다. 어느 팔이 로봇 트레이에 놓는지 알려 주세요.
- 트레이 중심은 데모 무대 벽에서 안쪽으로 약 25cm, 바닥에서 약 22.5cm 높이입니다.
- 실제로 팔이 닿는지는 12/21에 같이 잽니다.

## 2-5. heartbeat 새 필드 `docked`·`medication`을 저장·표시해 주세요

**지금 서버**: `HeartbeatRequest` record에 없는 필드는 버립니다. 400은 안 나지만, 저장되는 payload에도 남지 않아 화면에 안 나옵니다.

| 필드 | 값 | 화면 |
|--------|--------|--------|
| `docked` | `true` / `false` (항상 실림) | 로봇 카드에 "HOME 대기" 표시. 2-4의 약 싣기 조건 |
| `medication` | `null` 또는 `{"command_id": "cmd-012", "state": "..."}` | 복약 패널에 배달 상태 |

`medication.state`

| 값 | 뜻 |
|--------|--------|
| `delivering` | 명령을 받은 때부터 할머니 자리에서 음성 안내를 하기 전까지 |
| `delivered` | 사람을 확인하고 음성 안내를 재생함 (이후 15초 대기·복귀 중에도 그대로) |
| `person_not_seen` | 도착해서 360° 둘러봐도 사람이 없음 → 안내 못 하고 복귀. **응급 아님** |
| `aborted` | 전달 전에 응급이나 주행 실패로 중단됨 |

- 마지막 값을 다음 배달까지 매 heartbeat에 계속 싣습니다. **`(command_id, state)`가 바뀔 때만** 화면 로그·알림에 반영해 주세요.
- `command_id`로 어떤 약품 작업의 배달인지 이어 붙이면 됩니다.

## 2-6. mmWave 버튼은 고정 좌표 하나만 보내 주세요

**지금 서버**: `RobotCard.vue`에 x·y 입력 칸이 있고 기본값이 (2.4, 1.05)입니다. 이 좌표는 우리 지도 밖이라 로봇이 `failed(target_out_of_map)`을 보고합니다.

**부탁**: 입력 칸을 없애고, 버튼이 고정 좌표 **(-0.50, 0.50)**을 보내게 해 주세요. 실물 값은 12/21에 드립니다. 설정값 하나로 빼 두면 편합니다.

**이유**: 쓰러진 인형은 두께가 5cm라 로봇의 라이다(거리 센서)에 안 보입니다. 좌표가 인형에서 어긋나면 로봇이 돌아가다가 인형을 밟습니다. 12/15 시뮬레이션에서 0.8m 어긋난 좌표를 주었더니 인형 위에 90초 끼였습니다. 실제 사람은 라이다에 보이므로, 작은 인형으로 하는 데모에서만 생기는 제약입니다.

## 2-7. 평면도를 우리 데모 무대로 바꿔 주세요

1절 표의 `floorplan.js` 값을 그대로 쓰면 됩니다. 12/21에 실물을 잰 뒤 다시 드립니다.

## 2-8. 문구와 활동 그래프

- `IncidentDetail.vue`의 "로봇이 순찰로 돌아갑니다"를 "로봇이 HOME으로 돌아갑니다"로 바꿔 주세요. 해제 뒤 로봇은 HOME으로 갑니다.
- 활동 그래프(`ActivityPanel.vue`)는 순찰 중에 모은 관찰값을 전제로 합니다. **`docked=true`인 heartbeat의 `person`은 그래프에서 빼 주세요.** HOME에서는 카메라가 벽을 보므로 "사람 없음"이 방이 비었다는 뜻이 아닙니다.

## 2-9. 재시작 이어 가기 (인터페이스 정의서에 없던 규칙)

로봇이 응급 중에 재시작하면 **같은 `event_id`로** 응급을 이어 갑니다.
- heartbeat는 `boot_id`가 새것이고 `event_id`는 그대로입니다. 같은 사고의 연속으로 처리해 주세요.
- 관제에는 `assessment_updated`(`detail.reason=robot_restarted`)가 옵니다. 영상이 켜져 있었으면 `stream_id`도 다시 실립니다(2-1).
- 저장된 응급이 1시간보다 오래됐으면 로봇이 `emergency_ended`(`detail.reason=robot_restarted_stale`)로 닫습니다.

---

# 3. 인터페이스 정의서에 없던 새 값 전체 목록 (참고표)

## 명령 (heartbeat 응답)

| 명령 | parameters | 로봇 동작 | 서버 상태 |
|--------|--------|--------|--------|
| `check_resident` | 없음 | 좌표 없이 출동 (2-3) | **추가 필요** |
| `medication_reminder` | 서버 것 그대로 | 약 배달 (2-4) | 있음 |

## `command_result.error` 값 (`status=failed`일 때)

| 값 | 뜻 |
|--------|--------|
| `busy_emergency` | 응급 중이라 거절 (인터페이스 정의서에 있던 값) |
| `invalid_parameters` | `simulate_mmwave`의 x·y가 숫자가 아님 |
| `target_out_of_map` | 좌표가 방 밖 |
| `nav2_unavailable` | 주행 모듈(NAV2)이 안 떠 있음 |
| `not_in_emergency` | 응급이 아닌데 `end_emergency` |
| `event_mismatch` | `end_emergency`의 `event_id`가 진행 중 사고와 다름 |
| `not_docked` | HOME에 없어서 복약 거절 |
| `no_med_spot` | 할머니 자리 설정 없음 |
| `unsupported_command` | 로봇이 모르는 명령 |
| `expired` | 받았을 때 이미 `expires_at`이 지남 |

## heartbeat

| 필드 | 값 |
|--------|--------|
| `docked` | bool, 항상 실림 (2-5) |
| `medication` | null 또는 `{command_id, state}` (2-5) |
| `mode=error` + `modules.navigation=error` | 로봇이 끼어서 빠져나오기를 3번 실패함. 60초마다 스스로 다시 시도 |
| `modules` 키 | `camera`, `navigation`, `pose_detection`, `microphone`, `speaker` |

## events

| 어디 | 값 | 뜻 |
|--------|--------|--------|
| `emergency_started.source` | `activity_alarm` (새 값) | 활동 미감지 출동 (2-3) |
| `emergency_started.detail` | `null` | `stream_id`는 다른 이벤트로 옮김 (2-1) |
| `person_found.detail` / `arrived.detail` / `assessment_updated.detail` | `{"stream_id": "<event_id>"}` 또는 null | 영상 시작 (2-1) |
| `assessment_updated.detail` | `{"reason": "robot_restarted", ...}` | 재시작 이어 가기 (2-9) |
| `emergency_ended.detail` | `{"reason": "robot_restarted_stale"}` | 재시작했는데 너무 오래된 응급이라 로봇이 닫음 |
| `person_not_found.detail` | `checked_rooms`(둘러본 방 목록), `reason`(`too_dark`) 중 있는 키만. 둘 다 올 수 있음, 없으면 null | `too_dark`는 어두워서 확인 불가. "사람 없음"과 다름 |
| `capture_done.detail` | `{"total": 정수, "reason": 문자열 또는 null}` | 아래 표 |
| `evidence.surface` | `floor` / `furniture` / `unknown` | 사람이 바닥인지 가구 위인지 |
| `evidence.activity` | `stationary` / `moving` / `unknown` | |
| 순찰 중 카메라 발견의 `severity` | `emergency` 또는 `suspected` | 누운 것은 봤지만 10초 동안 움직임 없음을 확인하지 못하면 `suspected` |
| 순찰 중 카메라 발견의 `target` | 사람 추정 좌표 `{x, y}` | 인터페이스 정의서에서는 null 허용이었음 |
| `emergency_ended.severity` | 그 사고의 마지막 severity | |

`capture_done.detail.reason`

| 값 | 뜻 |
|--------|--------|
| `null` | 정상 |
| `face_not_visible` | 얼굴이 안 보임 (얼굴 없는 사진이라도 올림) |
| `person_not_visible` | 사진 0장 |
| `some_angles_unsafe` | 다른 각도에서 찍을 자리가 막힘 |
| `time_limit` | 60초 상한 |
| `emergency_ended` | 촬영 중 응급 종료 |
| `person_not_found` | 사람을 못 찾고 끝남 (total 0) |
| `privacy_zone` | 사진 금지 구역(욕실). 데모 무대에는 없음 |

## 관제 알림 등급 (제안)

| severity | 화면 |
|--------|--------|
| `emergency` | 경고음 + 팝업 |
| `suspected` | 소리 없이 목록 강조 |

같은 사고에서 `assessment_updated`로 severity가 바뀌면 그 등급으로 바꿔 주세요. 로봇은 애매해도 다 보내고(신고 누락 방지), 알림이 너무 잦아지는 문제는 관제 화면의 등급으로 줄이는 구조입니다.

---

# 4. 로봇 쪽에서 고칠 것 (터틀봇 담당, 12/19 전)

서버 코드를 읽다가 로봇 쪽 문제도 찾았습니다. 서버는 바꿀 필요가 없습니다.

| # | 문제 | 고칠 내용 |
|--------|--------|--------|
| 4-1 | 재시작 이어 가기의 `assessment_updated`에 `evidence`가 없어 400 | 마지막 관찰값으로 채움. 관찰이 없으면 모든 값을 `unknown`으로 |
| 4-2 | `emergency_started`가 400으로 버려지면 같은 사고의 뒤 이벤트가 전부 422 → 로봇 송신 대기열이 끝없이 재시도하며 막힘 | 시작 이벤트가 버려진 사고의 이벤트는 함께 버림 |
| 4-3 | `command_result.error`가 100자를 넘을 수 있음 → heartbeat 전체가 400 | 100자로 자름 |
| 4-4 | 인증 토큰 | `dev-tb3-01-token` (서버 `02_seed.sql` 값) |
| 4-5 | 로봇이 `medication_reminder`를 모름 | `medication_reminder`로 받음 (2-4) |
| 4-6 | 만료된 명령을 결과 없이 무시함 | 서버 Mock Robot 규칙대로 `failed(expired)` 보고 |

---

# 5. 이미 맞는 것 (확인 끝)

- **heartbeat**
  - `mode`·`nav_state` 값, `battery` 0 ~ 1, 오래된 `seq` 무시.
  - 매 응답에 수신 확인(`ack_command_id`)을 주고, 모르는 id도 확인해 주는 방식. 로봇이 결과를 다시 보고하는 규칙과 맞습니다.
  - `expires_at`은 `...T04:05:02.120Z` 꼴입니다. 로봇이 읽을 수 있습니다.
- **events**
  - 로봇이 보내는 type 8종, `abnormal_type` 4종(`fall_suspected`, `abnormal_posture`, `unresponsive`, `help_requested`)이 모두 서버 허용 목록 안에 있습니다.
  - `message_id` = `{event_id}-NN`, 같은 내용 재전송은 200, 다른 내용은 409, 사고 없는 이벤트는 422. 로봇의 재전송 규칙과 맞습니다.
- **captures**: multipart `meta`(JSON 문자열) + `image`(JPEG 640×480), `capture_id`는 UUID, 사고가 없으면 422.
- **command_id**: DB 자동 증가 번호라 서버를 재시작해도 겹치지 않습니다.
  - 단, **DB를 초기화하면**(`docker compose down -v`) `cmd-001`부터 다시 시작합니다. 로봇은 한 번 실행한 `command_id`를 기억하고 다시 실행하지 않으므로, DB를 초기화할 때는 로봇 프로그램도 다시 켜 주세요.
- **시각**: 로봇은 자기 시계로 `expires_at`을 판정합니다. 로봇 노트북과 서버 PC의 시계가 1분 넘게 어긋나면 명령이 모두 만료로 처리됩니다. 둘 다 인터넷 시간 동기화를 켜 두면 됩니다.

---

# 6. 「서버–터틀봇 연동 안내 및 명세 변경 확인 요청」 질문에 대한 답

| 질문 | 답 |
|--------|--------|
| event_id 재부팅 규칙 (boot_id를 넣자는 제안) | **지금 형식 `evt-YYYYMMDD-NNNN`을 유지해 주세요.** 로봇이 번호를 파일에 저장하므로 재부팅해도 새 사고 번호는 겹치지 않습니다. 같은 event_id를 다시 쓰는 경우는 재시작 이어 가기(2-9)뿐이고, 의도한 동작입니다. boot_id를 넣으면 이어 가기가 깨집니다 |
| 등록 안 된 event_id 이벤트 → 422 | 그대로 좋습니다. 로봇은 422를 재시도합니다(4-2로 막힘만 풀어 둠) |
| 재시도 간격 (서버 권장 0.5 → 5초) | 로봇은 1 → 10초입니다. 기능상 차이가 없어 그대로 둡니다 |
| 만료된 명령 처리 | 로봇이 `failed(expired)`를 보고합니다(4-6) |
| `medication_reminder`를 받으면 로봇이 하는 일 | HOME에서 뒤로 빠져나옴 → 할머니 자리 0.7m 앞 → 사람 확인 → 음성 안내 → 15초 대기 → HOME 복귀. 사람이 없으면 360° 둘러보고 `person_not_seen` 보고 후 복귀(응급 아님) |
| 모형 약 색·슬롯 | 서버 초기 데이터(`02_seed.sql`)의 MED_A 빨강·A1, MED_B 파랑·B1대로 갑니다. 모형 약 3D 프린팅은 터틀봇 담당이 이 색으로 맞춥니다 |
| 분류함(트레이) 개수 | 로봇 트레이는 1개입니다. 한 번 배달에 약 블록 1개로 맞춰 주세요 |
| 12/19 시험 4단계 "해제하면 로봇 카드가 순찰로" | HOME 대기 운영에서는 "대기(`idle`) + HOME 복귀 → `docked=true`"가 기대값입니다 |

---

# 7. 12/19 연동 시험 순서 제안

로봇은 시뮬레이션(Gazebo)으로 띄웁니다. 실물 로봇은 12/21부터입니다.

| 순서 | 하는 일 | 기대 결과 |
|--------|--------|--------|
| 1 | 로봇을 HOME 대기로 띄움 | 로봇 카드 "온라인", `mode=idle`, `docked=true` |
| 2 | heartbeat 10초 끊기 | "연결 확인 중" → 30초 "응답 없음" → 복구 |
| 3 | mmWave 버튼 (고정 좌표) | `emergency_started`(simulation) → `arrived`(stream_id) → **영상 열림** → `person_found` → 사진 → `capture_done` |
| 4 | 해제 | `emergency_ended`, 로봇 HOME 복귀, `docked=true` |
| 5 | 활동 미감지 버튼 | `emergency_started`(activity_alarm) → 탐색 중 영상 없음 → 바닥 `person_found`(stream_id) → **영상 열림** → `assessment_updated`(emergency) |
| 6 | 해제 | 4와 같음 |
| 7 | 약품 작업 실행 (약품 제어기를 모의 모드로) | `docked=true` 확인 → `prepared` → `medication_reminder` → `completed` → `medication.state` `delivering` → `delivered` → HOME 복귀 |
| 8 | HOME이 아닐 때 약품 작업 | 로봇이 `failed(not_docked)` (또는 서버가 약 싣기를 기다림) |
| 9 | 응급 중 mmWave 버튼 | `failed(busy_emergency)` |
| 10 | 응급 중 로봇 프로그램 재시작 | 같은 event_id로 `assessment_updated`(robot_restarted, stream_id) → 영상 다시 열림 |

준비물: 서버 주소(`http://<서버IP>:8080`), 로봇 노트북 IP(영상 주소용), 같은 공유기.

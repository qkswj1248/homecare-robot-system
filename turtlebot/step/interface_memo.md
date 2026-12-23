# 로봇 → 서버 인터페이스 메모 (12/13~, 터틀봇 담당 → 서버·약품 담당)

기준 문서는 `ref/02-기술스택_SW구조도_인터페이스_정의표.pdf` 이다. 아래는 명세가 값을 정해 두지 않아 로봇이 채우는 것, 관제 쪽 동작에 영향을 주는 결정, 그리고 기준 문서에서 바꾸거나 더한 것이다.

**결정 방식 (12/14):** 인터페이스는 터틀봇 담당이 정해 서버·약품 담당에게 넘긴다(서버·약품 담당은 12/18부터 이 문서를 받아 작업). 기존 인터페이스는 최소한으로만 바꾸고, **바꾸거나 더한 항목마다 이유를 적는다.** 별도 합의 절차는 두지 않는다.

## A. 지금 로봇이 보내는 값 (명세에 목록이 없던 것)

| # | 어디 | 값 | 언제 |
|---|---|---|---|
| A1 | `capture_done.detail` | `{"total": 정수, "reason": 문자열 또는 null}` | 촬영이 끝날 때. 다른 키는 없음 |
| A2 | `capture_done.detail.reason` | `null`(정상) / `face_not_visible`(얼굴 안 보임, 얼굴 없는 사진이라도 올림) / `person_not_visible`(사진 0장) / `some_angles_unsafe`(추가 각도 자리가 막힘) / `time_limit`(60초 상한) / `emergency_ended`(촬영 중 응급 종료) / `person_not_found`(사람을 못 찾고 끝남, total 0) | |
| A3 | `command_result.error` | `busy_emergency`(명세) / `invalid_parameters`(simulate_mmwave 의 x·y 이상) / `target_out_of_map`(좌표가 방 밖) / `nav2_unavailable`(주행 모듈 없음) / `not_in_emergency`(응급 아닌데 end_emergency) / `event_mismatch`(end_emergency 의 event_id 가 진행 중 사고와 다름) | status=failed 일 때 |
| A4 | `evidence.surface` | `floor` / `furniture` / `unknown` | 사람 박스 아래점을 바닥에 투영해서 판단 |
| A5 | `evidence.activity` | `stationary` / `moving` / `unknown` | 경로 B 를 suspected 로 신고할 때는 `unknown` 일 수 있음 |
| A6 | 경로 B(`robot_camera`) 의 `severity` | `emergency`(바닥 누움 + 10초 정지 확인) 또는 **`suspected`**(누움은 봤지만 정지 확인을 못 함) | 명세 예시는 emergency 만 있었음 |
| A7 | 경로 B 의 `target` | 사람 추정 좌표 `{x, y}` (명세: null 허용) | 바닥 투영, 시뮬 오차 0.06~0.10m |
| A8 | heartbeat `mode=error` + `modules.navigation=error` | 로봇이 끼어 복구 3회 실패, 또는 순찰 연속 실패 3회 | 60초마다 스스로 재시도 |
| A9 | `emergency_ended.severity` | 그 사고의 마지막 severity | |
| A10 | `arrived` / `nav_failed` / `person_found` / `person_not_found` 의 `detail` | `null` | |
| A11 | `emergency_started.detail` | `{"stream_id": "<event_id>"}`. 영상 송출 도구가 없으면 `null` | 시청 주소는 서버가 만든다: `http://<로봇 노트북 IP>:8889/<stream_id>` (MediaMTX WebRTC) |

## B. 관제 쪽 동작에 영향을 주는 결정 (12/13)

1. **알림 등급**: 로봇은 애매해도 다 보낸다(신고 누락 방지). 알람 피로는 관제가 등급으로 줄인다.
   - `severity=emergency` → 경고음 + 팝업
   - `severity=suspected` → 소리 없이 목록 강조
   - 같은 사고에서 `assessment_updated` 로 severity 가 바뀌면 그 등급으로 전환
2. **경로 A 격상**: 로봇이 가서 바닥 누움 + 10초 정지를 확인하면 `assessment_updated` 로 `suspected → emergency`.
3. **로봇이 스스로 끝내는 사고**(도전 기능, 아래 C): 로봇이 `emergency_ended` 를 `detail: {"reason": "self_recovered"}` 로 보낸다.
   서버는 사고를 자동 해결하지 않고 **"확인 필요"** 로 표시한다(경고음 없음). 명세의 "로봇 모드 종료로 사고를 자동 해결하지 않는다" 유지.

## C. 도전 기능에서 새로 생길 값 (12/17~18 구현 예정, 아직 안 보냄)

"괜찮으세요?" 확인 흐름: 바닥 누움 + 10초 정지 → 즉시 suspected 신고 → 로봇 스피커로 질문 →
무응답 10초 또는 "도와줘" → emergency / "괜찮다" → 옆에서 누움→앉음 변화 확인(60초) → 확인되면 스스로 종료, 못 앉으면 emergency.
질문할 수 없는 상태(스피커·응답 입력 없음)면 묻지 않고 바로 emergency.

| # | 어디 | 값 |
|---|---|---|
| C1 | `evidence.voice_response` | `unknown`(묻지 않음·물을 수 없음, 지금 값) / `responded_ok` / `help_requested` / `no_response` |
| C2 | heartbeat `modules.speaker` | `ok` / `error` / `unknown` (지금은 항상 unknown) |
| C3 | 새 명령 `person_response` (나중) | `parameters: {"answer": "ok" \| "help"}`. 관제 화면 버튼으로 사람 응답을 대신 넣는 데모용. 로봇은 먼저 노트북 키보드 입력으로 만들고, 서버 쪽이 준비되면 받는다 |
| C4 | `emergency_ended.detail.reason` | `self_recovered` (B3) |

## E. 재전송·재시작 때 서버가 지켜 줘야 할 것 (Step 7 시험에서 확인, 12/13)

1. **같은 `message_id` 재전송 = 같은 성공 응답, 저장은 한 번** (명세 그대로). 로봇은 ACK 응답이 오다 끊기면 같은 이벤트를 또 보낸다.
   서버가 재시작해도 이 판정이 유지돼야 한다(DB 의 message_id 유니크 키면 충분). 사진은 `capture_id` 로 같은 규칙.
2. **`command_id` 는 서버 재시작 뒤에도 겹치지 않게** 발급해 달라 (UUID 또는 DB 시퀀스). 로봇은 같은 `command_id` 를 한 번만
   실행하므로, 재시작 뒤 `cmd-001` 같은 번호를 다시 쓰면 그 명령을 '이미 실행함'으로 보고 무시한다 (Mock 서버에서 실제로 생김).
3. **로봇이 끊긴 동안 쌓인 이벤트는 복구 뒤 순서대로 몰려 온다**. 각 이벤트의 `ts` 는 로봇에서 생긴 시각이라 수신 시각과 다를 수
   있다 → 타임라인은 `ts`(또는 message_id 순번)로 정렬. 하루 넘게 못 보낸 항목은 로봇이 포기한다.
4. **응급 중 로봇 재시작 → 응급을 이어 간다 (12/13 결정, 로봇 쪽 구현됨)**
   - 로봇은 진행 중인 응급(event_id, 경로, 목표 좌표, severity, 다음 message 번호)을 로컬 SQLite에 저장한다.
   - 재시작하면 **같은 `event_id`로 `mode=emergency`** 를 복구한다. heartbeat의 `boot_id`는 새것이고 `event_id`는 그대로다.
   - 재시작 전에 영상 송출이 시작돼 있었으면(H절) 다시 시작하고, 목표 좌표로 다시 접근한다.
   - 관제에 `assessment_updated`를 보낸다. detail은 `{"reason": "robot_restarted"}`이다. 이유: 관제가 '같은 사고가 끊겼다 이어졌다'를 알아야 타임라인이 맞는다.
   - `end_emergency`는 정상 처리하고, `emergency_ended`도 보낸다.
   - 서버에 부탁할 것:
     - 같은 `event_id`로 `boot_id`만 바뀐 heartbeat를 "같은 사고의 연속"으로 처리해 달라.
     - 재시작 사이의 공백(heartbeat 끊김)은 "연결 확인 중/응답 없음" 판정 그대로 표시하면 된다.

## F. 설계 결정에서 새로 생긴 값 (12/13)
바꾼 이유(근거)는 `step/design_decisions.md`의 각 번호 절에 있다. 지금 이벤트 detail은 `capture_done`만 `{total, reason}`이고 나머지는 null이다(B절). 아래 값은 그 규칙을 넓힌다(이유: 관제가 "사람 없음"과 "확인 불가"처럼 결과의 성격을 구분해야 함).

| # | 값 | 어디에 | 뜻 |
|---|---|---|---|
| 3 | `person_not_found` detail `reason=too_dark` | events | 어두워 확인 불가. "사람 없음"이 아니다. 영상 송출은 유지. **로봇 쪽 구현됨 (12/13)** |
| 3 | `observation_quality=unavailable`, `detected=null` | heartbeat (기존 값) | 영상이 너무 어두워 관찰 불가 |
| 4 | `capture_done` `reason=privacy_zone` | events | 사진 금지 구역(욕실)이라 사진을 올리지 않음. 실시간 영상은 유지(**→ H절 제안: 욕실은 골격 영상 기본**). **로봇 쪽 구현됨 (12/13)** (`capture_done` detail은 이미 `{total, reason}` 형식) |
| 7 | 곁에 있던 다른 사람의 자세(서 있음·앉음·숙임) | `emergency_started` evidence 또는 detail | 쓰러진 사람 곁에 누가 있었음 |
| 8 | `mode=charging` (기존 값), 이벤트 `battery_low`(새 type 후보) | heartbeat, events | 배터리 하한이라 순찰을 멈추고 충전 구역으로 감 |
| 10 | `assessment_updated` detail `reason=robot_restarted` | events | 응급 중 재시작 뒤 같은 event_id로 이어 감 (E4) |
| 10 | `emergency_ended` detail `reason=robot_restarted_stale` | events | 재시작했는데 저장된 응급이 1시간(설정값)보다 오래돼 이어 가지 않고 로봇이 닫음 |
| 12·13·14 | 판단 이유 `lying_on_floor_cannot_get_up`, `repeated_unconfirmed`, `refall_during_rest` | 지금은 로봇 로그에만 | 관제에 보여 줄지 정해야 함 |
| 12 | `emergency_started` evidence `activity=moving` (기존 값) | events | 바닥에 누운 채 움직이는데 60초 동안 못 일어남 → suspected. 예전엔 움직이면 신고하지 않았다 |
| 16 | VLM 장면 설명 문장 | 이벤트나 필드 미정 | 관제 참고용 상황 설명(확장 기능) |

## G. 컨셉 전환으로 새로 생긴 값 (12/13, 12/14 수정)
바꾼 이유는 `step/concept.md`에 있다: 평소엔 독 대기, 활동 미감지 알림으로 출동(좌표 없음), 복약 배달. 이름은 모두 가칭이다. 원칙은 기존 필드와 값을 최대한 다시 쓰는 것이다.

**활동 미감지 출동 = 좌표 없는 경로 A**
`check_resident`를 받으면 로봇이 바로 사고를 연다. 이후 흐름은 경로 A(`simulate_mmwave`)와 같다.

| 값 | 어디에 | 뜻 |
|---|---|---|
| 명령 `check_resident` (parameters 없음) | heartbeat 응답 명령 | 활동 미감지 알림 → 출동. `command_result`는 즉시 `completed`. 응급 중이면 `failed`(`busy_emergency`) |
| `emergency_started` `source=activity_alarm`(새 값), `severity=suspected`, `abnormal_type=unresponsive`(기존 값), `target=null`, `evidence=null` | events | 출동 시작 = 사고 시작. 실시간 영상·녹화 LED도 이때 켠다(경로 A와 같음). **→ H절 제안: 영상·LED는 바닥 발견 때로 늦춘다** |
| 바닥에서 발견: `person_found` → `assessment_updated`(suspected → emergency) | events | 기존 B2 격상 규칙 그대로 |
| 침대에서 발견: `person_found` evidence `surface=furniture`(A4 기존 값), `activity=moving/stationary`, `room=bedroom` | events | 정상 판정 이벤트는 없다. suspected로 두고 관제가 판단해 `end_emergency`로 닫는다. **추가 각도 사진은 찍지 않는다**(자는 사람 둘레를 돌지 않음) |
| 미발견: `person_not_found` detail `{"checked_rooms": ["living", "bedroom"]}` | events | A10(detail null)의 예외. 관제가 전화·보호자·방문 절차를 밟은 뒤 닫는다 |

- 로봇 재시작: 목표 좌표가 없는 사고라 기존 규칙대로 `emergency_ended`(`robot_restarted_stale`)로 닫힌다. 관제가 필요하면 `check_resident`를 다시 보낸다.

**독과 복약**

| 값 | 어디에 | 뜻 |
|---|---|---|
| heartbeat `docked` (bool, 새 필드, **로봇 쪽 구현됨 12/14**) | heartbeat | 독에 정차함. 서버가 이 값을 보고 Dobot 적재를 지시. 항상 실림(독 없는 순찰 운영이면 `false`). 독에 들어가는 동안·대기 중 `mode=idle` |
| 명령 `deliver_medication` (**로봇 쪽 구현됨 12/14**) | heartbeat 응답 명령 | Dobot 적재 완료 뒤 서버가 보냄. `command_result`는 접수 즉시: `completed` / `failed`(`not_docked`, `busy_emergency`, `no_med_spot`(설정에 할머니 자리 없음), `nav2_unavailable`) |
| heartbeat `medication` (새 필드, **로봇 쪽 구현됨 12/14**) | heartbeat | `null`(부팅 뒤 배달 전) 또는 `{"command_id": "...", "state": ...}`. 마지막 값을 다음 배달까지 계속 싣는다 |

`medication.state`
- `delivering`: 접수 ~ 할머니 자리에서 음성 재생 전
- `delivered`: 사람을 확인하고 **음성 알림을 재생한 시점**에 확정한다. 그 뒤 15초 대기와 독 복귀 중에 응급이 생겨도 덮어쓰지 않는다
- `person_not_seen`: 도착 뒤 360° 둘러봐도 사람이 없음 → 알림 못 하고 복귀(응급 아님)
- `aborted`: `delivering` 도중(전달 전)에 응급 인터럽트나 주행 실패가 났을 때만

- 배달은 40~60초 걸린다. 그래서 `command_result`를 끝까지 미루지 않는다. 미루면 그동안 명령 칸이 막히고 만료 처리와도 충돌한다. 배달 결과는 위 `medication` 필드로 보낸다. events는 계속 "사고 단위"로만 쓴다.
- 서버는 `(command_id, state)` 조합이 바뀔 때만 화면 로그·알림에 반영한다(값이 heartbeat마다 반복되므로).

## H. 사생활 송출 규칙 (12/14, G절 변경)
**바꾼 이유:** 활동 미감지 알림은 오경보가 많다. 출동하자마자 영상을 보내면 오경보만큼 빈집·자는 모습이 관제로 나가 사생활 침해 반론을 막을 수 없다. 자세한 논리는 `step/concept.md`의 "사생활 방어" 절. 원칙: **집 안 원본 영상은 바닥에 쓰러진 사람을 확인했을 때만 관제로 나간다.** 그 전에는 로봇이 노트북에서 판정만 하고, 관제에는 글자 이벤트만 보낸다.

**규칙표**

| 상황 | 관제로 나가는 것 | 사진 |
|---|---|---|
| 탐색 중 (`check_resident` 출동 ~ 발견 전) | 글자 이벤트만 | 없음 |
| 침대·소파 위, 누워도 되는 구역 안 발견 (`surface=furniture` 또는 구역 안) | 영상 없음 | 골격 이미지 1장(원본 대신) |
| **바닥 발견 (`person_found` `surface=floor`) / 응급 격상** | **원본 실시간 영상 + 녹화 LED** | 원본 |
| 미발견·확인 불가 (`person_not_found`) | 사유만 (`checked_rooms`, `too_dark`, 갈 수 없었던 방) | 없음 |
| 욕실 | 골격 영상 기본 | 금지 (F4 그대로) |
| 경로 A 좌표 도착 (`arrived`) | 원본 실시간 영상 (이동 중에는 없음) | 원본 |
| 관제사 강제 열람 | 원본, 시간 제한 | 요청 시 |

- 바닥에 요를 깔고 자는 집은 설치 때 그 자리를 "누워도 되는 구역"(방 다각형 설정)에 등록한다. 그러면 침대와 같이 처리된다.
- 송출이 시작되면 그때부터 종료(`emergency_ended`)까지 유지한다.

**인터페이스 변경**

| # | 변경 | 필수 여부 |
|---|---|---|
| H1 (**로봇 쪽 구현됨 12/14**) | `stream_id`를 `emergency_started` detail에서 빼고, **송출을 시작하는 이벤트의 detail**에 싣는다: 바닥 `person_found`, 경로 A `arrived`. 관제 화면은 `stream_id`를 받은 때부터 영상 칸을 연다. 그 전에는 "영상 없음(탐색 중)"으로 표시 | **필수**. 이유: 송출 시점을 늦췄으니, 미리 주소를 주면 관제 화면이 '대기'와 '장애'를 구분하지 못한다. 필드 이름은 그대로 두고 싣는 이벤트만 옮겨 변경을 최소화 |
| H2 | captures meta에 `image_type`(`raw` / `skeleton`) 추가 | 선택. 이유: 가구 위 발견 사진을 원본 대신 골격 이미지로 보내므로 관제가 종류를 알아야 한다 |
| H3 | 명령 `request_live_view`(parameters 없음): 관제사 강제 열람. 로봇은 원본 송출을 시작하고 음성으로 다시 고지하며, 그 이벤트 detail에 `stream_id`를 싣는다 | 선택. 이유: 로봇이 사람을 못 알아봐 영상이 안 켜지는 경우를 관제가 직접 풀 수단 |

**서버·관제 쪽 운영 규칙 (로봇 코드 변경 없음)**
- 출동 순서: 활동 미감지 = 전화 → 응답 없음 → `check_resident`(로봇은 방문을 대체). 레이더 낙상 = 전화와 출동을 동시에.
- 강제 열람: 사유 입력, 감사 기록(누가·언제·왜), 자동 종료 시간.
- 열람 주체: 영상·사진은 인가된 관제사만. 보호자에게는 글자 상태만.
- 녹화하지 않는다(범위 제외 그대로). 사진은 사고가 닫히면 보관 기간 규칙에 따라 지운다(기간은 서버 담당이 정함).

**로봇 쪽 구현 범위**
- 필수: H1(송출 시작 시점 이동) — **구현됨(12/14)**. 녹화 LED도 송출 중에만 켠다(`tb3_pi` GPIO 노드 **구현됨 12/15**). 응급 중 재시작 때는 재시작 전에 송출 중이었을 때만 다시 켜고, 그 `assessment_updated`(`robot_restarted`) detail에 `stream_id`를 싣는다. 출동 음성 고지("안심 로봇이 확인하러 갑니다") — **구현됨(12/15)** (`simulation`·`activity_alarm` 최초 출동 시 로봇 내부 `/tb3/speech` 토픽으로 클립 키 발행, 서버 인터페이스 변경 없음).
- 선택: 가구 위 골격 이미지(H2), 강제 열람(H3). 욕실 골격 영상은 데모 아레나에 욕실이 없어 설계 규칙으로만 둔다.

## I. 서버 구현에 맞춘 로봇 쪽 변경 (12/15, 로봇 쪽 구현됨)
서버 담당이 인계 문서(`TEAM_SHARED/handoff-server.md`)를 반영한 뒤 「서버 – 인계 문서 반영 결과 및 로봇 쪽 확인 요청」(`TEAM_SHARED/refs/`)으로 로봇 쪽 요청을 보냈다. 서버 저장소 코드(`homecare-robot-system`)를 직접 읽고 찾은 문제도 함께 고쳤다. 서버 쪽에서 바꿀 것은 없다.

| # | 변경 | 이유 |
|---|---|---|
| I1 | **HOME 정차 중 heartbeat `person` = `detected: null`, `observation_quality: unavailable`** (관찰 불가 값) | 서버 요청. HOME에서는 카메라가 벽을 보므로 "사람 없음(false)"이 아니라 "볼 수 없음"이다. 서버는 이 값을 활동 그래프에서 뺀다 |
| I2 | **응급 중 그 사고의 `person_found`를 보내기 전에는 heartbeat `person.detected=true`를 `false`로 낮춘다** (자세·방·확신도도 `unknown`/null). `person_found`를 보낸 뒤에는 비전 값을 그대로 보낸다 | 서버 요청. 서버 Mock에서 사고 상세는 "사람 없음"인데 로봇 카드는 "누워 있음"으로 어긋났다. 사람 발견의 정본은 `person_found` 이벤트로 정한다. 대가: 출동 중 비전이 먼저 본 순간은 heartbeat에 늦게 드러난다(이벤트는 그대로 즉시) |
| I3 | 서버 명령 이름 **`medication_reminder`를 받는다**. 동작·응답은 `deliver_medication`(G절)과 같다(접수 즉시 `completed` / `failed`). `parameters`(`job_id`, `medication_id`, `medication_name`, `destination`)는 로그에만 남긴다 | 서버는 이미 이 이름으로 구현했다. 로봇이 맞추면 서버는 고칠 게 없다. `deliver_medication`은 시뮬 시험용으로 남긴다 |
| I4 | **만료된 명령은 실행하지 않고 `command_result failed(expired)`로 보고**(응급 중 거절보다 먼저 판정). 예전에는 결과 없이 무시했다 | 서버 요청(서버 Mock 규칙). 서버는 만료 명령을 더 보내지 않으므로 기능 차이는 없고, 관제 화면에 만료가 보이게 된다 |
| I5 | 명령 처리 중 예외는 `error=internal_error`(고정 코드, 자세한 내용은 로봇 로그). 모든 `error`는 100자로 자른다 | 서버는 정한 코드만 한글로 표시한다. 그리고 `error`가 100자를 넘으면 heartbeat 전체를 400으로 거절해, ACK를 못 받은 결과가 매번 다시 실려 로봇이 "응답 없음"이 된다 |
| I6 | 재시작 이어 가기 `assessment_updated`(`robot_restarted`, E4)에 **`evidence`를 싣는다**: 모든 값 `unknown` | 서버는 `assessment_updated`에 `evidence`를 필수로 요구한다(없으면 400). 재시작 직후라 관찰한 값이 없다 |
| I7 | 이벤트 송신: **`emergency_started`가 거절(400 등)되면 같은 `event_id`의 뒤 이벤트는 보내지 않고 버린다.** 같은 이벤트가 422를 60초(`unknown_event_limit_sec`) 넘게 받아도 버리고 그 사고를 버린다 | 서버는 사고가 없으면 422를 준다. 로봇은 422를 재시도하고 순서를 지키므로, 시작이 거절된 사고 하나 때문에 다음 사고 이벤트까지 영원히 막혔다. 60초 규칙은 로봇 재시작으로 거절 기록을 잃은 경우용 |
| I8 | 서버 토큰 `dev-tb3-01-token`(서버 개발용, 서버 저장소 `02_seed.sql`). `robot.yaml`은 Mock용 `dev-token` 그대로 두고, 시연 PC는 환경변수 `TB3_SERVER_TOKEN`으로 넣는다 | 토큰을 저장소 설정에 적지 않는 규칙 유지 |

**서버에 알릴 것 (답신)**
- 오류 코드: 서버 목록 8개 외에 로봇이 쓰는 코드는 `nav2_unavailable`(주행 모듈 없음), `no_med_spot`(할머니 자리 설정 없음), `internal_error`(로봇 내부 오류) 셋이다. 한글 표시를 추가해 달라.
- 영상 주소: `STREAM_BASE_URL` = `http://<로봇 노트북 IP>:8889`, 경로는 `stream_id` 그대로(= `event_id`, 예 `evt-20261219-0001`). MediaMTX 설정은 http(암호화 없음), 다른 출처 허용(`*`), WebRTC 데이터는 UDP 8189.
- 시연은 WSL이 아니라 같은 노트북의 듀얼부팅 Ubuntu에서 한다. 노트북 IP는 그 Ubuntu에서 `hostname -I`로 확인해 12/19에 알린다.

## D. 영상 송출 방식 (참고)

카메라 → 로봇 노트북 ffmpeg(H.264) → **RTSP** → MediaMTX(로봇 노트북) → **WebRTC** → 관제 브라우저.
명세의 "WHIP 등" 중 올리는 구간만 RTSP(노트북 안). 관제가 보는 쪽은 WebRTC 그대로라 서버는 stream_id 로 주소만 만들면 된다.

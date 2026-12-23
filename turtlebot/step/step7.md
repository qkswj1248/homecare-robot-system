# Step 7. 응급 해제, 로컬 재전송 큐, 끊김 처리

## 목표
관제에서 응급을 해제하면 로봇이 `end_emergency` 를 받아 종료하고 순찰로 돌아간다. 네트워크가 끊겨도 응급 이벤트를 잃지 않게 로컬 큐에 보관했다가 다시 보낸다.

## 완료 기준
- [x] heartbeat 응답 `end_emergency` → 응급 종료 → `emergency_ended` → 순찰 복귀 (Step 5 에서 기본 동작 구현: event_id 확인, 종료 이벤트, 순찰 재개. 영상 정리·큐 확인은 여기서)
- [x] `command_result` 를 서버가 `ack_command_id` 를 줄 때까지 매 heartbeat에 재보고
- [x] 서버를 끄고 응급 이벤트 발생 → 서버 재시작 후 빠짐없이 도착 (중복 저장 없음)
- [x] 로봇 프로세스 재시작 시 `boot_id` 가 바뀌고, 큐에 남은 이벤트가 재전송됨
- [x] 응급 흐름 전체(시작 → 접근 → 사진 → 해제) 10회 중 9회 성공

## 환경
- 시뮬레이션 + Mock 서버 (가능하면 실제 Spring 서버와 통합 테스트)

## 할 일
- [x] `end_emergency`: `event_id` 가 현재 응급과 같은지, `expires_at` 지났는지 확인
- [x] 종료 시 영상 송출 중단, `mode` patrol 복귀, heartbeat `event_id` = null
- [x] `command_result {command_id, status(completed/failed), error}` 재보고 로직
- [x] 로컬 영속 큐(SQLite): events·captures 저장 → 서버 ACK 후 제거
- [x] 이벤트 전송 실패: 즉시 최대 3회 재시도 → 큐 보존 → 재연결 시 순서대로 재전송
- [x] 재시도 규칙: timeout·422·429·5xx 는 backoff 재시도, 400·401·403·409 는 재시도 없이 로그
- [x] 사진 422(event_id 미등록): 약 30초 backoff 재시도 후 로컬 보관
- [x] 같은 `message_id` 재전송은 서버가 중복 저장 안 하는지 Mock/실서버에서 확인
- [x] 끊김 시나리오 테스트: 서버 10초 / 30초 중단, 와이파이 끊김, 로봇 재시작 (Gazebo SV·D30·RS, 와이파이 끊김은 Mock 장애 주입 refuse 로 흉내 — 실물 와이파이는 12/21~23)

## 참고
- 서버 판정: 10초 미수신 "연결 확인 중", 30초 "응답 없음". 같은 `boot_id` 의 오래된 `seq` 로 최신 상태를 덮지 않음
- 응급 해제는 권한 있는 담당자만. 로봇 모드 종료와 사고 해결 상태는 서버가 따로 관리

## 진행 기록

| 날짜 | 한 일 | 막힌 점 / 메모 |
|---|---|---|
| 12/13 | **재전송 큐·끊김 처리**: `outbox.py`(SQLite `~/.tb3/outbox.db`, WAL, events·captures 한 파일, ACK 되면 지우고 `done` 표에 기록, 하루 넘은 항목 포기). `EventSender` 가 큐에서 꺼내 순서대로(앞 것이 ACK 돼야 다음) 보냄: 즉시 3회 → backoff 1→10초 계속, 200·201 ACK, 400·401·403·409 버림. 복구되면 `on_link` 로 사진 큐를 깨움. `CaptureUploader`: emergency_started ACK 뒤에만(재시작 뒤엔 `done` 표로 확인), 30초 빠른 재시도 → 큐에 보관(next_try 30초 뒤, 새 사진을 막지 않음). 노드: 시작할 때 이전 실행에서 남은 큐 개수 로그, heartbeat 30번마다 큐 크기. Mock 서버: `/mock/fault`(refuse·503·timeout·ack_lost, 초·경로 지정), `--state-file`(재시작해도 받은 기록·중복 판정 유지), 중복 수신 수. 단위 테스트 78 (Step 7: 9). Gazebo `tools/sim/step7_sim_run.sh` | end_emergency 의 event_id·만료 확인, command_result 재보고, 영상 정지·mode patrol·event_id null 은 Step 3·5·6 에서 이미 구현돼 있어 시험만. RS 첫 실행은 판정 버그(재시작 직후 mode=idle 을 patrol 로 기대) → 순찰 복귀를 기다리게 고침 |
| 12/13 | **Gazebo 끊김·재시작·반복 시험** 통과 (`step/data/step7_sim_result.txt`) | Mock 서버를 재시작하면 `cmd-001` 부터 다시 발급 → 로봇이 '이미 실행한 command_id' 로 보고 simulate_mmwave 를 무시 (규칙대로 동작). Mock 이 상태 파일에 명령 번호도 저장하게 고침. 실제 서버도 재시작 뒤 command_id 가 겹치면 안 됨 → 합의 메모 E2 |
| 12/13 | **응급 중 재시작 → 같은 응급 이어 가기** (설계 결정 10번, 합의 메모 E4): `incident_store.py` + Outbox `state` 표에 진행 중인 응급(event_id, source, severity, 목표·사람 위치, 마지막 message 번호, 사진 게이트, 촬영 끝남 여부, 시작 시각)을 시작·이벤트·사람 확인·사진마다 저장, emergency_ended 때 지움. 재시작하면 NAV2 준비 뒤 같은 event_id로 mode=emergency 복구, 영상 다시 송출, `assessment_updated`(detail reason=robot_restarted), 사람 위치로 다시 접근·확인. 촬영을 이미 끝냈으면 다시 찍지 않음. 1시간(`incident_max_resume_sec`)보다 오래된 응급은 `emergency_ended`(reason=robot_restarted_stale)로 닫음. 장면 RS 기대 결과 변경. 단위 테스트 +3 | RS·LOOP 3/3 통과(`step/data/step7_resume_sim_result.txt`): 재시작 0.6초 뒤 같은 응급 이어 감, 다음 message 06부터, 이벤트 8개 message_id 연속·중복 0, 사진 1장·capture_done 1개, end_emergency 성공. 시뮬엔 ffmpeg가 없어 영상 재송출은 미확인 |
| 12/15 | **서버 구현에 맞춤** (서버 회신, interface_memo I절): HOME 정차 중 `person` 관찰 불가 값, 응급 중 `person_found` 전 `detected` 낮춤, `medication_reminder` 별칭, 만료 명령 `failed(expired)`, 예외 `internal_error`·`error` 100자, 재시작 `assessment_updated` evidence, 시작 거절 사고의 뒤 이벤트 버림(+422 60초). 단위 시험 151 통과, Gazebo `scenario dock,med` + `medication_reminder` 수동: HOME heartbeat 151개 모두 `detected=null`, 출동 중 첫 `detected=true`는 `person_found` 0.15초 뒤 | 만료 명령은 Mock 이 만료 전에 내보내지 않아 시뮬에서 못 봄 → 단위 시험으로만 확인. 시연 PC(듀얼부팅 Ubuntu)는 토큰을 환경변수 `TB3_SERVER_TOKEN`으로 |

## 결과 보고

- 완료일: 12/13 (시뮬레이션 + Mock 서버. 실제 Spring 서버 통합은 12/19~20 공동 연동 점검)
- 완료 기준 충족 여부: 5개 모두 충족
  | 기준 | 결과 |
  |---|---|
  | end_emergency → emergency_ended → 순찰 복귀 | LOOP 10회 모두 completed, mode=patrol, event_id=null |
  | command_result 를 ack 받을 때까지 재보고 | `CommandTracker` (Step 3) + 단위 테스트 |
  | 서버 끈 채 응급 → 재시작 후 빠짐없이, 중복 없이 | SV: 서버 꺼진 동안 경로 B 응급 시작 → 10초 뒤 재시작 → emergency_started·person_found·capture_done·사진 1장 순서대로, message_id 연속, 중복 0 |
  | 로봇 재시작 → boot_id 바뀜, 큐 재전송 | RS: 503 동안 이벤트 3개·사진 1장 쌓임 → 재시작(boot_id 36ae6303 → 30d469ae) → 모두 도착, 중복 0 |
  | 응급 흐름 전체 10회 중 9회 | LOOP **10/10** (침실 (1.6, −0.45)·거실 (−0.5, 0.5) 번갈아, 회당 21~87초) |
- 결과물: `tb3_core/outbox.py`, `events.py`·`captures.py`(큐 사용), `robot_node.py`(큐 연결), `test/test_step7.py`, `mock_server/mock_server.py`(`/mock/fault`, `--state-file`), `tools/sim/step7_sim_run.sh`·`step7_sim_test.py`, `step/data/step7_sim_result.txt`, 합의 메모 `step/interface_memo.md` E
- 측정값:
  - 30초 끊김(D30): 서버 판정 0초 ok → 10.0초 checking → 30.2초 lost → 복구 1초 안에 ok, 끊긴 동안 쌓인 arrived·person_found·capture_done·사진이 복구 뒤 4~6초 안에 도착
  - 서버 재시작(상태 파일): 받은 이벤트 5개·사진 1장 그대로, 같은 message_id 재전송은 저장 안 함
  - ACK 유실(단위 테스트 ack_lost): 서버 저장 1번, 로봇 재전송 1번 이상
- 남은 문제 / 넘길 것:
  - 응급 중 로봇 재시작 → 로봇은 순찰로 다시 시작, 서버 사고는 열린 채 (관제 end_emergency 는 not_in_emergency 실패). 재시작 뒤 응급을 이어 갈지 → 필수 기능 뒤 설계 결정 (합의 메모 E4)
  - 실제 와이파이 끊김은 Mock 장애 주입(refuse)으로 흉내만 함 → 12/21~23 실물에서 공유기 끄기로 한 번 확인
  - 실제 Spring 서버와의 중복 판정·command_id 발급 방식은 12/19~20 연동 점검에서 확인


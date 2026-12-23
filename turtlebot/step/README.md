# 터틀봇 담당 구현 Step

각 스텝 파일에 목표, 완료 기준, 할 일이 있고, 아래쪽 '진행 기록'과 '결과 보고'는 구현하면서 직접 채운다.
필드 이름의 기준은 `ref/02-기술스택_SW구조도_인터페이스_정의표.pdf` 이다.

| Step | 내용 | 환경 | 선행 |
|---|---|---|---|
| [1](step1.md) | Gazebo SLAM 맵 생성 ✅ 12/11 | 노트북 시뮬 | - |
| [2](step2.md) | NAV2 방 이름 이동 `go_to` ✅ 12/12 | 노트북 시뮬 | 1 |
| [3](step3.md) | 순찰 노드 + heartbeat ✅ 12/12 | 노트북 시뮬 + Mock 서버 | 2 |
| [4](step4.md) | YOLO Pose 낙상 필터 ✅ | 노트북 웹캠 | - (1~3과 병행) |
| [5](step5.md) | 응급 시작 경로 A·B ✅ 12/12 | 시뮬 + 웹캠 | 3, 4 |
| [6](step6.md) | 접근 정차 + WebRTC + 사진 | 시뮬 → 실물 | 5 |
| [7](step7.md) | 응급 해제, 재전송 큐, 끊김 처리 | 시뮬 + 서버 | 5 |

설계 결정(투자자·면접관 관점 검토): [design_decisions.md](design_decisions.md)

컨셉 전환·데모 3장면·아레나 배치·하드웨어 결정 (12/13): [concept.md](concept.md)

데모 시나리오(1부 녹화할 3장면 진행표, 2부 회귀 시험용 데모 1·2·리허설 결과): [demo_scenario.md](demo_scenario.md)

서버 인계(02 명세 이후 바뀐 로봇 인터페이스, 서버 코드 대조 결과, 12/15): [TEAM_SHARED/handoff-server.md](../TEAM_SHARED/handoff-server.md)

일정 제약: 실물 하드웨어(터틀봇 Pi4, 카메라)는 12/21~12/23 3일만 쓸 수 있다. 그 전에는 노트북(VRAM 6GB)과 Pi4만 있으므로 1~7을 시뮬레이션과 웹캠으로 끝내 두고, 실물 3일은 이식·통합·리허설에 쓴다.

공통 값
- `robot_id`: `tb3-01`, `map_id`: `home-01`
- 방 이름: `living` / `bedroom` / `kitchen` / `bathroom`
- 시간: ISO 8601 offset 포함 (`2026-12-11T13:05:02.120+09:00`)
- 좌표: map 좌표계, m, yaw rad
- 모든 요청 헤더: `Authorization: Bearer <토큰>` (설정 파일)

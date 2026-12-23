## 전체 (완전 가림 제외)

| 방법 | 넘어짐 검출 (재현율) | 오경보 (넘어지지 않은 장면) | VLM 호출 |
|---|---|---|---|
| A YOLO 단독 | 48/69 (70%) | 0/15 (0%) | 0 |
| B YOLO+VLM (12/19 첫 설계: 애매할 때만) | 56/69 (81%) | 0/15 (0%) | 9/84 (11%) |
| B' 같은 호출 + 최종 판단 신고 상한 | 57/69 (83%) | 0/15 (0%) | 9/84 (11%) |
| C YOLO+VLM (후보 확장, 지금 코드) | 58/69 (84%) | 0/15 (0%) | 11/84 (13%) |
| C' 같은 호출 + 최종 판단 신고 상한 | 59/69 (86%) | 0/15 (0%) | 11/84 (13%) |
| R1 VLM 단독 (참고) | 66/69 (96%) | 0/15 (0%) | 84/84 |
| R2 YOLO 또는 VLM, 매 장 호출 (참고) | 66/69 (96%) | 0/15 (0%) | 84/84 |

## 사람 인식 (사람 있는 장면)

| | 넘어진 사람 | 서 있는 사람 |
|---|---|---|
| YOLO 후보 conf≥0.30 | 61/69 (88%) | 12/12 (100%) |
| YOLO 확정 conf≥0.55 | 59/69 (86%) | 12/12 (100%) |
| VLM person=yes | 69/69 (100%) | 12/12 (100%) |

빈 장면 3장: YOLO 후보 0, VLM person=yes 0

완전 가림 6장(사람 4, 빈 상자 2)의 VLM 답: no/none. 사람이 있어도 없어도 같은 사진이라 판정 대상이 아니다. 대신 VLM 이 가려짐을 말하면 정책이 다시 보기를 1번 더 한다.

## 넘어짐 검출: 가림별

| | 장수 | A YOLO | B 첫 설계 | B' 신고 상한 | C 후보 확장 | C' 신고 상한 | R1 VLM | R2 매 장 |
|---|---|---|---|---|---|---|---|---|
| full | 4 | 0% | 0% | 0% | 0% | 0% | 0% | 0% |
| half_feet | 12 | 83% | 92% | 92% | 92% | 92% | 100% | 100% |
| half_head | 12 | 83% | 100% | 100% | 100% | 100% | 100% | 100% |
| none | 45 | 62% | 73% | 76% | 78% | 80% | 93% | 93% |

## 넘어짐 검출: 자세별

| | 장수 | A YOLO | B 첫 설계 | B' 신고 상한 | C 후보 확장 | C' 신고 상한 | R1 VLM | R2 매 장 |
|---|---|---|---|---|---|---|---|---|
| lying_back | 25 | 68% | 72% | 72% | 76% | 76% | 92% | 92% |
| lying_front | 23 | 70% | 87% | 87% | 87% | 87% | 100% | 100% |
| lying_side | 25 | 60% | 72% | 76% | 76% | 80% | 80% | 80% |

## 넘어짐 검출: 몸 방향별 (θ, 0=머리가 카메라 쪽)

| | 장수 | A YOLO | B 첫 설계 | B' 신고 상한 | C 후보 확장 | C' 신고 상한 | R1 VLM | R2 매 장 |
|---|---|---|---|---|---|---|---|---|
| 0 | 9 | 0% | 22% | 22% | 44% | 44% | 100% | 100% |
| 135 | 9 | 100% | 100% | 100% | 100% | 100% | 100% | 100% |
| 180 | 9 | 11% | 44% | 56% | 44% | 56% | 67% | 67% |
| 45 | 21 | 81% | 95% | 95% | 95% | 95% | 100% | 100% |
| 90 | 25 | 84% | 84% | 84% | 84% | 84% | 84% | 84% |

## 넘어짐 검출: 거리별 (m)

| | 장수 | A YOLO | B 첫 설계 | B' 신고 상한 | C 후보 확장 | C' 신고 상한 | R1 VLM | R2 매 장 |
|---|---|---|---|---|---|---|---|---|
| 0.4 | 15 | 60% | 87% | 87% | 93% | 93% | 93% | 93% |
| 0.5 | 14 | 71% | 86% | 86% | 86% | 86% | 86% | 86% |
| 0.7 | 15 | 67% | 73% | 80% | 80% | 87% | 93% | 93% |
| 0.8 | 14 | 71% | 79% | 79% | 79% | 79% | 86% | 86% |
| 1.0 | 15 | 60% | 60% | 60% | 60% | 60% | 93% | 93% |

## 비용

- VLM 응답: 90/90 정상, 형식 위반·오류 0, 중앙값 1.20s, 최대 1.25s, 3초 초과 0
- YOLO 추론(회전 포함): 중앙값 50ms

## 판정이 갈린 장면

| 파일 | 정답 | YOLO | VLM (person/posture/surface/occluded) | A | B | C | R2 |
|---|---|---|---|---|---|---|---|
| fallen_lying_back_th0_d0.4_none | fallen | 0.55 unknown | yes/lying/floor/none | 0 | 0 | 1 | 1 |
| fallen_lying_back_th0_d0.7_none | fallen | 0.17 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_back_th0_d1.0_none | fallen | 0.00 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_back_th180_d0.4_none | fallen | 0.83 unknown | yes/lying/floor/none | 0 | 1 | 1 | 1 |
| fallen_lying_back_th180_d1.0_none | fallen | 0.00 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_back_th45_d0.8_half_feet | fallen | 0.11 none | yes/lying/floor/frame_edge | 0 | 0 | 0 | 1 |
| fallen_lying_front_th0_d0.4_none | fallen | 0.84 unknown | yes/lying/floor/none | 0 | 1 | 1 | 1 |
| fallen_lying_front_th0_d0.7_none | fallen | 0.00 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_front_th0_d1.0_none | fallen | 0.00 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_front_th180_d0.4_none | fallen | 0.89 sitting | yes/lying/floor/none | 0 | 1 | 1 | 1 |
| fallen_lying_front_th180_d0.7_none | fallen | 0.67 unknown | yes/lying/floor/none | 0 | 1 | 1 | 1 |
| fallen_lying_front_th180_d1.0_none | fallen | 0.17 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_front_th45_d0.5_half_feet | fallen | 0.90 unknown | yes/lying/floor/frame_edge | 0 | 1 | 1 | 1 |
| fallen_lying_side_th0_d0.4_none | fallen | 0.87 unknown | yes/lying/floor/none | 0 | 1 | 1 | 1 |
| fallen_lying_side_th0_d0.7_none | fallen | 0.47 unknown | yes/lying/floor/none | 0 | 0 | 1 | 1 |
| fallen_lying_side_th0_d1.0_none | fallen | 0.00 none | yes/lying/floor/none | 0 | 0 | 0 | 1 |
| fallen_lying_side_th180_d0.4_none | fallen | 0.88 standing | yes/sitting/floor/none | 0 | 0 | 0 | 0 |
| fallen_lying_side_th180_d0.7_none | fallen | 0.78 unknown | yes/sitting/floor/none | 0 | 0 | 0 | 0 |
| fallen_lying_side_th180_d1.0_none | fallen | 0.56 standing | yes/standing/floor/none | 0 | 0 | 0 | 0 |
| fallen_lying_side_th45_d0.5_half_head | fallen | 0.77 unknown | yes/lying/floor/frame_edge | 0 | 1 | 1 | 1 |
| fallen_lying_side_th45_d0.8_half_head | fallen | 0.62 unknown | yes/lying/floor/frame_edge | 0 | 1 | 1 | 1 |

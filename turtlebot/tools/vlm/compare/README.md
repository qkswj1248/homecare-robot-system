# YOLO 단독 vs YOLO+VLM 인식 성능 비교

정답이 있는 Gazebo 장면을 찍어 **한 시점(멈춘 로봇이 본 사진 한 장)** 단위로 넘어짐 판정을 비교한다.
결과와 해석: `step/data/vlm/compare/summary.md`, `TEAM_SHARED/vlm_ambiguity_plan.md` 10절.

```bash
# 1) 시뮬 (로봇 모델은 capture.py 가 지움)
ROS_DOMAIN_ID=77 ros2 launch tb3_home sim_home.launch.py gui:=false
# 2) 장면 90장 촬영 (약 10분) → 폴더/*.jpg + labels.json
python3 tools/vlm/compare/capture.py ~/tb3_sim_out/vlm_compare
# 3) 채점 (VLM 서버 필요)
bash tools/vlm/serve.sh start
python3 tools/vlm/compare/evaluate.py ~/tb3_sim_out/vlm_compare step/data/vlm/compare
# 판정 규칙만 바꿨을 때: 저장된 YOLO·VLM 답으로 다시 채점
python3 tools/vlm/compare/evaluate.py --rescore step/data/vlm/compare
```

## 장면 (90장)
| 묶음 | 장수 | 정답 |
|---|---|---|
| 바닥 누움 3자세(옆·바로·엎드림) × 몸 방향 θ 5(0 머리가 카메라 쪽 ~ 180 발이 카메라 쪽) × 거리 3(0.4·0.7·1.0m) | 45 | 넘어짐 |
| 절반 가림(머리 쪽 / 발 쪽) 3자세 × θ 2(45·90) × 거리 2(0.5·0.8m) | 24 | 넘어짐 |
| 완전 가림(책장 크기 상자 바로 뒤) 2자세 × 거리 2 | 4 | 넘어짐 |
| 서 있음, 얼굴 방향 4 × 거리 3 | 12 | 넘어지지 않음 |
| 빈 장면 3 + 가림 상자만 2 | 5 | 넘어지지 않음 |

- 카메라: `vcam.sdf` (로봇 카메라와 같은 640×480, 화각 0.942rad, 높이 0.107m). 로봇 모델 없이 자리를 정확히 놓으려고 썼다.
- 가림 상자: `occluder.sdf` (책장 크기). `tools/sim/occlusion/shelf.sdf` 는 카메라 영상에 그려지지 않았다(재질 정의 문제로 보임).
- 침대 위 누움은 넣지 않았다: 카메라가 침대 윗면보다 낮아 원리상 보이지 않고, 지도 구역(`lying_allowed_zones`)이 거른다.
- 프레임은 시뮬 시각(헤더 stamp)으로 장면을 바꾼 뒤 0.5초 이후 것만 쓴다. 받은 시각으로 거르면 이전 장면 프레임이 2~3장 섞였다.

## 비교하는 방법
| | 넘어짐 판정 |
|---|---|
| A YOLO 단독 | YOLO 확정(conf≥0.55) + 자세 lying = 지금 정책의 누움 확정 |
| B YOLO+VLM (설계) | A, 또는 **정책이 멈춰 보는데 YOLO 가 누움을 확정 못 한 장면**에서만 VLM 을 불러 `person=yes, posture=lying, surface=floor/unclear` |
| B' 신고 상한 | B 와 같은 호출에서 `person=yes, surface=floor/unclear` (최종 판단 `vlm_person_on_floor` 로 suspected 신고가 나가는 경우) |
| C YOLO+VLM (후보 확장, 지금 코드) | B 의 호출 조건에 '후보 0.30~0.55 + sitting/unknown + 박스 안 잘림' 추가 (`vlm_candidate_stop`) |
| R1 VLM 단독 (참고) | 모든 장면에 VLM |
| R2 매 장 VLM (참고) | A 또는 R1. 호출 조건을 넓히면 얼마나 더 잡는지 |

VLM 호출 조건은 `policy.decide` 순찰 분기와 같다: `conf≥0.30 & lying`(누움 후보) 또는 `conf≥0.55 & sitting/unknown & 박스가 화면 아래에 안 잘림`, 그리고 YOLO 가 이미 누움 확정이 아님.

## 한계
- 한 시점 한 장 비교다. 실제 정책은 시간 누적(2초 창의 70%), 다시 보기(최대 3번), 정지 판정을 더 한다. 그래서 A 의 놓침이 곧 '사람을 못 찾음'은 아니다.
- 마네킹 모델 1종, 시뮬 조명. 실물 카메라 원본으로 다시 재야 한다.

# 애매한 경우에만 VLM 보조 판단 — 구현 계획 (네이티브 Ubuntu)

작성 12/19 · 담당: 터틀봇 담당 · 상태: **구현·Ubuntu 실측 완료 (12/19)**, 기본값 `vlm_enabled: false` · 결과는 9절

## 0. 결론: 이 작업은 네이티브 Ubuntu에서 한다

시연 노트북은 지금 WSL을 쓰는 노트북과 **같은 기기의 듀얼부팅 Ubuntu 22.04**다. VLM 작업은 Ubuntu로 넘어가서 하는 게 맞다.

| 이유 | 설명 |
|---|---|
| VRAM을 실제 조건으로 재야 함 | 6GB에 YOLO26m-pose + VLM을 같이 올리는 게 이 작업의 가장 큰 위험. WSL은 Windows 화면·드라이버가 VRAM을 같이 쓰고 CUDA를 한 겹 거쳐서, 측정값이 시연 때와 다르다 |
| llama.cpp CUDA 빌드 | 네이티브에서 빌드한 바이너리를 시연 때 그대로 쓴다. WSL에서 만든 건 옮겨 쓸 수 없음 |
| 지연 시간 | "3초 안에 답" 기준을 시연 환경에서 재야 의미가 있다 |
| 일정 | 12/21부터 HW 시간엔 코드 작성 금지. 12/20까지 Ubuntu에서 끝나 있어야 함 |

WSL은 Gazebo 장면 시험용으로 계속 써도 되지만, **VLM 지연·VRAM 숫자는 Ubuntu에서 잰 것만** 문서와 발표에 쓴다.

## 1. 목표와 범위

**목표**: 평소에는 YOLO Pose + 규칙 정책(`tb3_core/policy.py`)으로 돌고, 규칙이 "애매함"으로 분류한 순간에만 VLM에 사진 한 장을 물어 **다음 행동 선택을 돕는다**. VLM은 관제사에게 보여 줄 문장을 만드는 용도가 아니다.

**하는 것**
- 정책이 이미 애매하다고 보는 4곳에서만 호출 (2절)
- 답은 열거값 JSON만 받음. 형식이 틀리거나 3초를 넘기면 버리고 규칙 결과를 씀
- 설정 `vlm_enabled` (기본 `false`). 실물에서 문제가 생기면 끄기만 하면 됨

**하지 않는 것**
- `emergency_started`를 VLM 답을 기다려서 보내기 (CLAUDE.md 원칙)
- 규칙이 이미 내린 신고를 VLM이 취소하기
- 순찰 중 매 프레임 호출, 이동·주행 명령을 VLM이 직접 만들기
- 복약 트레이 확인, 장애물 종류 인식 (이번 범위 밖)

## 2. 호출 지점 (`policy.py`의 기존 reason 기준)

| 정책 reason | 지금 동작 | VLM 답을 쓰는 방법 |
|---|---|---|
| `unclear_posture_on_floor` (순찰 중) | 멈춰서 관찰 | `person=yes`이고 `posture=lying`이면 관찰 시작 시점부터 후보로 봄 (관찰은 그대로 함) |
| `posture_unclear_change_viewpoint` | 정해진 각도 목록 순서대로 다시 보기 | `look_from`으로 후보 순서만 바꿈. 실제 접근점과 안전 확인은 지금처럼 costmap과 `geometry.py` |
| `lost_change_viewpoint` | 다시 보기 | `occluded_by != none`이면 "사라짐"이 아니라 "가려짐"으로 기록하고 다시 보기 계속 |
| `final_call` (다시 보기 다 씀) | 누운 시간이 쌓였으면 suspected, 아니면 dismiss | dismiss로 끝나려던 경우에 `person=yes`이고 `surface=floor`이면 **suspected로 올림** |

### 비대칭 원칙 (질문 방어 핵심)
VLM은 결론을 **위험 쪽(신고·더 보기)으로만** 바꿀 수 있다. 규칙이 신고로 정한 것을 내리지 못한다. 사람을 놓치는 비용(방치)이 헛신고 비용보다 훨씬 크기 때문이다. VLM이 틀려도 최악은 "suspected 헛신고 1건"이다.

## 3. 입출력

**입력**: 지금 카메라 프레임 640×480 JPEG + `person_observation`의 `box` 주변을 넉넉히 자른 영상 (박스가 없으면 전체 프레임) + 짧은 질문.

**프롬프트 요지** (영어로 쓰는 게 작은 모델에 유리)
> 이 사진에 사람 또는 **사람 모형(마네킹)**이 있는가? 있다면 자세, 놓인 면, 무엇에 가려졌는지, 더 잘 보려면 로봇이 어느 쪽으로 가야 하는지 아래 JSON으로만 답하라.

마네킹을 명시하지 않으면 VLM이 3D 프린트 마네킹을 "인형"으로 보고 `person=no`라고 답할 수 있다.

**출력 스키마** (llama-server의 JSON 스키마 제약으로 강제)
```json
{
  "person":      "yes | no | unclear",
  "posture":     "lying | sitting | standing | unclear",
  "surface":     "floor | bed | sofa | unclear",
  "occluded_by": "blanket | furniture | frame_edge | none",
  "look_from":   "left | right | closer | none"
}
```

## 4. 환경 준비 (Ubuntu, 12/19~20)

1. **llama.cpp CUDA 빌드**
   ```bash
   sudo apt install -y build-essential cmake libcurl4-openssl-dev
   git clone https://github.com/ggml-org/llama.cpp ~/tb3_tools/llama.cpp
   cd ~/tb3_tools/llama.cpp && cmake -B build -DGGML_CUDA=ON && cmake --build build -j --config Release
   ```
2. **모델**: 1순위 `Qwen/Qwen3-VL-4B-Instruct-GGUF`의 Q4_K_M + mmproj. 파일 이름은 받기 전에 모델 페이지에서 확인한다.
   ```bash
   ~/tb3_tools/llama.cpp/build/bin/llama-server -hf Qwen/Qwen3-VL-4B-Instruct-GGUF:Q4_K_M \
       -ngl 99 -c 4096 --host 127.0.0.1 --port 8090
   ```
   VRAM이 모자라면 순서대로: ① `-c 2048` ② mmproj를 CPU로 (`--no-mmproj-offload`) ③ 2B 모델로 내림 ④ VLM만 관제 서버 노트북에서 실행 (로봇은 멈춰 있을 때만 부르므로 네트워크 지연은 문제 없음)
3. **VRAM 확인**: Gazebo 없이 `vision_node`(YOLO26m-pose)를 띄운 상태에서 llama-server를 올리고 `nvidia-smi`로 합계를 적는다. 기준: **합계 5.5GB 이하**
4. **스모크 시험**: `figure_3d/`의 마네킹 웹캠 사진(서 있음·누움 각 2장 이상)과 Gazebo 캡처를 넣어 JSON 형식이 지켜지는지, 마네킹을 `person=yes`로 보는지, 응답 시간이 얼마인지 확인

## 5. 구현 할 일 (파일별)

- [x] `tb3_core/vlm_client.py` (ROS 무관): llama-server `/v1/chat/completions`에 이미지(base64)와 스키마를 보내고, 타임아웃·HTTP 오류·스키마 위반이면 `None`. 응답을 dataclass로 반환
- [x] `tb3_core/policy.py`: `decide()`가 관찰 요약의 `vlm` 필드(없으면 `None`)를 읽어 2절의 4곳에만 반영. `vlm=None`이면 지금과 결과가 완전히 같아야 함
- [x] `tb3_core/robot_node.py`
  - 카메라 최신 프레임 1장을 보관 (지금 `stream_topic`은 응급 중에만 구독하므로 별도로)
  - 2절 reason이 처음 나온 순간 **별도 스레드**에서 VLM 호출 (정책 tick 0.2초를 막지 않음). 같은 관찰에서 중복 호출 금지, 자리당 최대 2회
  - 답이 오면 `Finding`에 저장해 다음 `summary()`부터 `vlm`으로 들어가게 함
  - `[VLM] 질문 이유 → 답 (지연 1.8s)` 형식으로 로그 → 발표 자료에 쓸 근거
- [x] `config/robot.yaml`: `vlm_enabled: false`, `vlm_url: http://127.0.0.1:8090`, `vlm_timeout_sec: 3.0`, `vlm_max_calls_per_spot: 2`
- [x] `test/test_vlm_policy.py`: 가짜 VLM 답으로 ① `vlm=None`이면 결과가 기존과 같음 ② VLM이 신고를 취소하지 못함 ③ `final_call`이 suspected로 올라감 ④ `look_from`으로 다시 보기 순서가 바뀜
- [x] `step/step5.md` 진행 기록 한 줄, `step/design_decisions.md`에 비대칭 원칙 기록

## 6. 검증 기준

| 항목 | 기준 |
|---|---|
| VRAM (YOLO + VLM) | 5.5GB 이하 |
| VLM 응답 시간 (640×480 한 장) | 중앙값 3초 이하 |
| JSON 형식 위반 | 20회 중 0회 |
| 마네킹 인식 (`person=yes`) | 웹캠·Gazebo 사진 10장 중 8장 이상 |
| 단위 시험 | 기존 `test_step5.py` 포함 전부 통과 |
| 시뮬 장면 | 책장 가림 장면(`tools/sim/occlusion`)에서 "규칙만" vs "규칙+VLM"의 다시 보기 횟수·확정까지 시간 비교 |

## 7. 중단 기준

**12/20 저녁까지** VRAM 기준이나 응답 시간 기준을 못 맞추면 `vlm_enabled: false`로 두고, 발표에서는 "확장 설계 + Ubuntu 실측값"으로만 설명한다. 12/21~23 HW 시간에는 VLM을 켜지 않는다(측정만 가능하면 백업 영상 녹화 뒤에).

## 8. 질문 방어용 요점

- **왜 VLM을 항상 안 쓰나**: 6GB에서 매 프레임은 불가능하고, 대부분의 장면은 YOLO+규칙으로 충분하다. 확신이 부족할 때만 더 비싼 판단을 부르는 것 자체가 능동 인지다.
- **VLM이 틀리면**: 비대칭 원칙. 신고를 막지 못하고, 최악은 suspected 헛신고. 타임아웃이면 규칙 결과.
- **한계**: 처음부터 이불을 완전히 덮은 사람은 YOLO 후보가 안 생겨 VLM이 불리지 않는다. "가려져 애매한 사람 확인"까지만 주장한다.

## 참고
- [Qwen/Qwen3-VL-4B-Instruct-GGUF](https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct-GGUF)
- [bartowski/Qwen_Qwen3-VL-4B-Instruct-GGUF (양자화 종류)](https://huggingface.co/bartowski/Qwen_Qwen3-VL-4B-Instruct-GGUF)
- [llama.cpp 멀티모달 문서 (`-hf`, `--mmproj`)](https://github.com/ggml-org/llama.cpp/blob/master/docs/multimodal.md)
- [llama.cpp 이슈: 서버 요청에 `json_schema` 사용 예](https://github.com/ggml-org/llama.cpp/issues/17071)

## 9. 구현·실측 결과 (12/19, 시연 노트북 Ubuntu 22.04, RTX 4050 Laptop 6GB)

### 환경 (계획서 4절과 다른 점)
- **llama.cpp 공식 미리 빌드 파일은 못 씀**: glibc 2.38(Ubuntu 24.04)이 필요하다. 22.04는 2.35라 소스에서 빌드했다.
- **CUDA 툴킷은 sudo 없이 설치**: NVIDIA 공식 pip 패키지(CUDA 13.0의 nvcc·런타임·cuBLAS·CCCL·NVML 헤더)를 `~/tb3_tools/cuda13`에 모았다. CUDA 12 pip 패키지에는 nvcc 본체가 없다. 드라이버 580이 CUDA 13.0을 지원한다.
- llama.cpp `b13494`, `-DCMAKE_CUDA_ARCHITECTURES=89`. 설치 전체: `bash tools/vlm/install.sh`, 서버: `bash tools/vlm/serve.sh start`
- 모델: `Qwen3VL-4B-Instruct-Q4_K_M.gguf`(2.5GB) + `mmproj-Qwen3VL-4B-Instruct-Q8_0.gguf`(0.45GB), `-ngl 99 -c 4096`

### 6절 기준 대비

| 항목 | 기준 | 결과 | |
|---|---|---|---|
| VRAM (YOLO26m-pose + VLM) | 5.5GB 이하 | **4549 MiB** (VLM 3990 + 비전 노드 532) | 통과 |
| 응답 시간 (640×480 한 장) | 중앙값 3초 이하 | **1.21초** (최대 1.45초, YOLO 동시 실행 중 1.23초) | 통과 |
| JSON 형식 위반 | 20회 중 0회 | **0/20** (Gazebo) + 0/9 (웹캠) | 통과 |
| 마네킹 인식 `person=yes` | 10장 중 8장 이상 | **Gazebo 18/18, 웹캠 8/8** (빈 장면 `no` 3/3) | 통과 |
| 자세 | (참고) | Gazebo 18/18, 웹캠 8/8 | |
| 단위 시험 | 전부 통과 | **166개 통과** (기존 151 + VLM 15) | 통과 |
| 시뮬 장면 | 책장 가림 규칙만 vs 규칙+VLM | **아직 안 함** (아래 headon 통합 확인만) | 남음 |

- Gazebo 사진: `tools/vlm/capture_sim.py`로 로봇 카메라 원본을 찍었다(누움 7자세·서 있음 2·빈 장면 1). 웹캠 사진은 판정 화면 캡처라 위쪽 글자 띠를 자르고 썼지만 **골격 선·박스가 남아 있어 VLM에 유리한 조건**이다. 실물 카메라 원본으로 다시 재야 한다.
- 데이터: `step/data/vlm/` (사진, `smoke_*.csv`, `headon_robot_log.txt`)
- **VLM이 돌 때 YOLO 추론이 느려진다**: 48ms → 154ms. VLM은 로봇이 멈춰 있을 때만 부르므로 순찰에는 영향이 없다.

### 구현하며 정한 것
- **사진은 전체 한 장 (`vlm_images: full`)**: 계획서 3절의 '전체 + 사람 주변 자른 사진'으로 보냈더니, 잘린 가장자리를 보고 매번 `occluded_by=frame_edge`(가려짐)로 답했다. 그러면 정책이 가려짐으로 알고 다시 보기를 1번 더 한다. 두 장 모드는 설정으로만 남겼다.
- **다시 보기·마지막 판단 직전에는 답을 기다린다 (최대 timeout + 1초)**: `look_from`(후보 순서)과 '가려짐' 판단은 다시 보기 지점을 고르기 전에 있어야 쓸모가 있다. 그래서 `reposition`(VLM_REASONS)과 마지막 판단의 `dismiss` 직전에만 이 자리에 머물며 답을 기다린다. **`report_emergency`는 절대 기다리지 않는다.** 순찰 중 `unclear_posture_on_floor`로 멈출 때는 기다리지 않고 관찰하는 동안 답을 받는다.
- **답은 찍은 시점에만 쓴다**: `look_from`·가려짐·'이 시점의 누움 후보'는 그 사진을 찍은 시점(`repositions` 번호)의 증거로만 쓴다. '바닥에 사람을 본 적 있음'(`vlm_floor_person`)은 자리를 옮겨도 유지한다.
- 가려짐(`occluded_by != none`)이면 `occluded_change_viewpoint`로 다시 보기를 **1번 더** 허용한다. 다 쓰면 `person_occluded`로 마지막 판단을 한다.
- 마지막 판단에서 올릴 때의 reason은 `vlm_person_on_floor(<why>)`, severity는 `suspected`다. 누워도 되는 구역이나 가구 위면 올리지 않는다.

### 시뮬 통합 확인 (headon: 거실, 머리가 로봇 쪽)
`step/data/vlm/headon_robot_log.txt`. 정면에서 자세 미확정 → `reposition` 직전 VLM 대기 → 답(지연 1.9초) → 옆으로 이동해 누움 확정 → 10초 정지 → `report_emergency(lying_on_floor_still)`. 신고는 규칙이 냈고 VLM을 기다리지 않았다.
- 이때 VLM은 머리가 카메라 쪽인 누움을 **`standing`으로 잘못 봤다**. Gazebo 원본 사진(`sim_lying_head_end_60cm`)에서는 맞혔으므로, 더 멀리 단축되어 보인 장면에서 틀린 것이다. 비대칭 원칙 덕분에 결과는 나빠지지 않았다(`person=yes`, `surface=floor`로 기록 → 마지막 판단이 dismiss였다면 suspected로 올라갔을 것).

### 남은 일
- 6절 시뮬 비교: 책장 가림 장면(`tools/sim/occlusion`)에서 '규칙만' vs '규칙+VLM'의 다시 보기 횟수와 확정까지 걸린 시간
- 실물 카메라 원본으로 인식률 재측정 (12/21 이후, 백업 영상 녹화 뒤)

## 10. YOLO 단독 vs YOLO+VLM 인식 성능 비교 (12/19, Gazebo)

방법·재현: `tools/vlm/compare/README.md`. 원자료: `step/data/vlm/compare/` (`summary.md`, `results.csv`, `labels.json`, 놓친 장면 `missed_by_yolo_vlm.jpg`).

**설계**: 정답이 있는 장면 90장을 로봇 카메라와 같은 사양(640×480, 화각 54°, 높이 0.107m)으로 찍었다. 바닥 누움 3자세 × 몸 방향 5 × 거리 3, 부분 가림 24, 완전 가림 4, 서 있음 12, 빈 장면 5다. **멈춘 로봇의 한 시점(사진 한 장)** 단위로 '넘어짐' 판정을 비교했다.
- **A YOLO 단독**: conf≥0.55 + `lying` (지금 정책의 누움 확정)
- **B YOLO+VLM (지금 설계)**: A, 또는 정책이 멈춰 보는데 YOLO가 누움을 확정 못 한 장면에서만 VLM을 부르고 `person=yes, posture=lying, surface=floor`이면 넘어짐. 호출 조건은 `policy.decide` 순찰 분기와 같다.
- **R2 (참고)**: VLM을 모든 장면에 부를 때 (A 또는 VLM)

**결과 (완전 가림 제외 84장: 넘어짐 69, 넘어지지 않음 15)**

| 방법 | 넘어짐 검출 | 오경보 | VLM 호출 |
|---|---|---|---|
| A YOLO 단독 | **48/69 (70%)** | 0/15 | 0 |
| B YOLO+VLM (설계) | **56/69 (81%)** | 0/15 | 9/84 (11%) |
| B' + 최종 판단 신고 상한 | 57/69 (83%) | 0/15 | 9/84 |
| VLM 단독 (참고) | 66/69 (96%) | 0/15 | 84/84 |
| R2 매 장 VLM (참고) | 66/69 (96%) | 0/15 | 84/84 |

| 몸 방향 θ (0 = 머리가 카메라 쪽, 180 = 발이 카메라 쪽) | A | B | R2 |
|---|---|---|---|
| 0 (9장) | 0% | 22% | 100% |
| 45 (21장) | 81% | 95% | 100% |
| 90 옆모습 (21장, 완전 가림 제외) | 100% | 100% | 100% |
| 135 (9장) | 100% | 100% | 100% |
| 180 (9장) | 11% | 44% | 67% |

- 사람 인식: 넘어진 사람을 YOLO는 후보(≥0.30)로 61/69(88%), VLM은 `person=yes`로 69/69 봤다. 서 있는 사람 12/12, 빈 장면 `no` 3/3.
- 비용: VLM 중앙값 1.20초(최대 1.25초, 형식 위반 0/90). YOLO는 50ms.

**해석**
1. **VLM을 지금 설계대로 붙이면 한 시점 넘어짐 검출이 70% → 81%(+11%p)이고 오경보는 늘지 않았다.** 늘어난 8장은 모두 YOLO가 사람은 확정했지만 자세를 `unknown`/`sitting`으로 본 장면(머리·발이 카메라 쪽 가까이, 부분 가림)이다.
2. **VLM이 더 잡을 수 있는 것(96%)과의 차이 15%p는 호출 조건 때문이다.** 놓친 13장 중 10장은 YOLO 신뢰도가 0.30 미만(8장)이거나 0.30~0.55에 `unknown`(2장: 0.47, 0.549)이다. 이 10장 모두 VLM은 바닥 누움으로 맞혔다. 정책이 '수상하지 않음'으로 순찰을 계속해 VLM을 부를 기회가 없었다. 주로 0.7m 이상에서 머리·발이 카메라 쪽인 누움이다.
3. **둘 다 못 잡는 장면**: 발이 카메라 쪽인 옆으로 누움(θ=180, 3장). YOLO는 `standing`, VLM은 `sitting`/`standing`으로 봤다. 다른 각도에서 다시 봐야 한다(정책의 다시 보기가 맡는 몫).
4. **완전 가림은 한 장으로 판정할 수 없다**: 사람이 있어도 없어도 사진이 바이트까지 같았다. VLM 답은 `person=no, occluded_by=none`이었다. **'가려짐 → 다시 보기 1번 더' 규칙은 부분 가림에서만 작동한다.** 부분 가림에서 VLM은 가구(`furniture`)가 아니라 `frame_edge`라고 답했지만 사람과 자세는 맞혔다.
5. VLM은 서 있는 사람·빈 장면에서 한 번도 넘어짐이라고 하지 않았다. 다만 음성 장면이 15장뿐이라 오경보율을 말하기엔 적다.

**한계**: 한 시점 비교다. 실제 정책은 2초 누적, 다시 보기(최대 3번), 다가가기를 더 하므로 A의 놓침이 곧 '사람을 못 찾음'은 아니다. 마네킹 1종에 흰색 단색이고 배경이 단순해 VLM에 유리하다. 실물 카메라 원본으로 다시 재야 한다.

**제안**: 호출 조건을 넓히면 B가 R2에 가까워진다. **(a)는 12/19 반영(아래 11절), (b)는 보류.**
- (a) **후보(0.30~0.55) + 자세 `unknown`/`sitting`에서도 멈춰 VLM에 묻기**: 이번 장면에서 2장(`lying_side_th0_d0.7`, `lying_back_th0_d0.4`)이 늘어 84%가 된다. 멈춤이 늘어나는 비용이 있다.
- (b) **순찰 지점 도착 때마다 VLM 1회 훑어보기**: YOLO가 0.30 미만으로 본 8장까지 대상이 되어 96%에 가까워진다. 지점마다 약 1.2초가 들고, '사람 있음'만으로 멈추면 오경보가 날 수 있어 비대칭 원칙(위험 쪽으로만) 안에서 '멈춰서 다시 보기'로만 쓰는 것이 맞다.

## 11. 후보(0.30~0.55) 자세 미확정에서도 VLM에 묻기 (12/19 반영, 10절 제안 a)

**규칙** (`policy.decide`, `PolicyConfig.vlm_candidate_stop`, 설정 `vlm_candidate_stop: true`, **`vlm_enabled: true`일 때만**)
- 순찰 중 후보(0.30~0.55)가 바닥에서 `sitting`/`unknown`이고, 박스가 화면 아래에 잘리지 않았고, 누워도 되는 구역·가구 위가 아니면 → `stop_and_observe(unclear_candidate_on_floor)` + VLM 질문. 멀면 다가간 뒤 관찰 시작 때 묻는다.
- VLM이 **바닥에 누운(또는 자세 불명) 사람**이라고 하면 → 기존 규칙 그대로(관찰 → 다시 보기 → 마지막 판단. `vlm_person_on_floor`로 suspected까지 갈 수 있음).
- VLM이 아니라고 하거나(사람 없음·서 있음·앉음·침대) 답을 못 받았는데, 그 자리에서 YOLO도 확정 검출·누움·누움 후보를 못 봤으면 → `dismiss(vlm_candidate_not_fallen)`, 순찰 재개. 그 자리는 `ignore_sec` 동안 무시한다.
- **비대칭 원칙 안이다**: 규칙만이면 애초에 멈추지 않는 자리이므로, 거두는 것은 VLM이 만든 멈춤만 되돌리는 것이다. 멈춘 사이에 YOLO가 누움을 확정하면 VLM 답과 상관없이 규칙대로 신고한다(시험으로 고정).
- `vlm_enabled: false`면 `vlm_candidate_stop`도 꺼져 규칙만일 때와 완전히 같다.

**확인**
- 단위 시험 5개 추가(`test_vlm_policy.py` ⑤): 꺼지면 안 멈춤, 서 있음·가구·구역·박스 잘림·0.30 미만은 안 멈춤, VLM 아니라고 함·실패 → 거둠, 답 대기 중엔 안 거둠, VLM 누움 → 다시 보기 → suspected, YOLO 누움 확정이면 VLM이 아니라고 해도 신고. 전체 208개 통과.
- 비교 실험 다시 채점(`evaluate.py --rescore`, 같은 YOLO·VLM 답): **넘어짐 검출 70%(YOLO) → 81%(첫 설계) → 84%(지금, VLM 호출 13%)**, 신고 상한 포함 86%, 오경보 0/15 그대로.
- Gazebo E2E (VLM 켠 `robot_node`):
  - 사람 없이 순찰 4바퀴 → 새 멈춤 0번
  - 비전 노드 대신 '후보 0.45 unknown' 관찰을 넣고 실제 카메라 화면(사람 없음)으로 물음 → `person=no`(1.2~1.3초) → `vlm_candidate_not_fallen` → 순찰 재개 (5번 모두). 헛후보 하나에 약 3초.
  - VLM 서버를 끈 채 같은 주입 → 연결 실패 → 거두고 순찰 재개.
  - 머리가 로봇 쪽 바로 누움(`lying_back`, 거실) → 이동 중 누움 후보로 기존 경로가 잡아 다시 보기 → `report_emergency(lying_on_floor_still)`. 새 경로와 충돌 없음.
- 구현하다 고친 것: 다가가기 목표에 못 가서 '이 자리에서 관찰'로 넘어가면 처음 질문이 빠져, 4초 뒤 다시 보기 직전에야 물었다 → 관찰 시작 때 바로 묻게 함.


## 12. 실물 결과 반영: YOLO 입력 960, VLM 일치 시 빠른 신고 (12/21)

실물(16cm 마네킹, 침실 바닥)에서 YOLO 확신도가 0.40~0.51에 머물러 확정(0.55)이 안 됐다. VLM은 12번 모두 "사람, 누움, 바닥"으로 맞혔지만, 규칙이 자리를 두 번 옮긴 뒤에야 신고해 관찰만 약 30초가 걸렸다.

**YOLO 설정 비교** (RTX 4050 Laptop. 실물 사진 3장을 조금씩 옮기고 밝기를 바꿔 24장씩, 시뮬은 10절과 같은 구성으로 새로 찍은 90장)

| | 실물 바닥 0.72m (중앙값 / 0.55 이상) | 실물 바닥 1.0m (중앙값 / 누움 후보) | 시뮬 넘어짐 확정 / 후보 (69장) | 시뮬 오경보 | 추론 시간 | VLM과 함께: VLM 지연 / VRAM |
|---|---|---|---|---|---|---|
| 26m 640 (전) | 0.43 / 17% | 0.25 / 46% | 47 / 47 | 0/15 | 43ms | 1.5초 / 4.6GB |
| **26m 960 (실물 기본)** | 0.61 / 79% | **0.46 / 100%** | 45 / 48 | 0/15 | 107ms | 1.7초 / 4.9GB |
| 26x 640 | 0.23 / 0% | 0.15 / 4% | 48 / 50 | 0/15 | 109ms | - |
| 26x 960 | **0.81 / 100%** | 0.35 / 62% | 48 / 50 | 0/15 | 259ms | 1.9초 / 5.2GB |

- 추론 시간은 회전까지 3번 추론하는 가장 느린 경우다. 순찰 중 처음 발견하는 거리(약 1m)에서 가장 잘 잡고 26x·960보다 2배 이상 빨라 **26m·960**으로 정했다. 실물은 `up.sh`의 `VISION_IMGSZ`, 시뮬은 640 그대로.
- 한계: 실물 원본은 3장(마네킹 1개, 방 1곳)뿐이다. 시뮬에서는 네 설정의 차이가 거의 없었다.

**빠른 신고 규칙** (`policy.vlm_yolo_agree`, 설정 `vlm_fast_suspect: true`, `vlm_enabled: true`일 때만)
- 관찰 중 YOLO가 누움 **후보**(0.30~0.55)이고, 같은 자리에서 VLM이 `person=yes, posture=lying, surface=floor`이며, 위치로 구한 곳이 바닥이면 → 자리를 옮기지 않고 `suspected` 신고(`vlm_yolo_lying_on_floor`).
- VLM은 침대 위 사람도 `floor`라고 답했다(12/21 실물). 그래서 침대 여부는 VLM이 아니라 **지도 구역**으로 정한다.
- VLM 혼자서는 신고하지 못하고, 신고를 취소하지도 못한다. 꺼져 있으면 예전과 같다.
- **묻는 시점**: 자리를 옮기기 직전 한순간이 아니라, 멈춰 자리 잡으면(2.5초) 바로 묻고 영상이 끊겼으면 들어올 때까지 다시 시도한다(`ask_vlm_early`). 처음 구현은 직전 한순간에만 물어, 영상이 1초 끊기자 질문 없이 자리를 옮겼다.
- 원인 확인용: `vlm_save_dir`에 폴더를 주면 VLM에 보낸 사진을 답과 함께 남긴다.

**확인** (YOLO 확정 기준을 일부러 0.99로 올려 애매한 누움을 만든 Gazebo E2E, 실제 VLM 사용)
- 발견부터 신고까지: 끔 23.8초(1번) → 켬 6.8, 7.2, 7.8초(3번). 실물 기록 재생에서는 관찰 시작부터 30초 → 7초, 침대 위 기록은 켜도 신고 안 함.
- 남은 약점: 머리 쪽만 보이고 배경과 색이 비슷한 마네킹(시뮬, 약 0.7m)에는 VLM이 거의 같은 사진에도 yes와 no를 섞어 답했다. YOLO가 누움이 아니라 `unknown` 후보로 볼 때 VLM이 no라고 하면 11절 규칙대로 지나간다(이번 시험에서 2번). 실물에서 확인이 필요하다.

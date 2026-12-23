"""판단 정책: 관찰 요약 → 고정된 스킬 목록 중 하나. ROS 와 무관한 순수 파이썬 (CLAUDE.md '피지컬 AI 컨셉').

    finding = Finding(cfg)                      # 순찰 중 이상 후보 하나를 따라가는 관찰 기록
    finding.update(obs, now, robot_stopped_since, surface, zone)
    d = decide(finding.summary(now), cfg)       # → Decision(skill, reason)

로봇 코어(robot_node)는 Decision.skill 을 그대로 실행만 한다. 규칙을 바꾸거나, 나중에 애매한 경우만
LLM 에게 '같은 스킬 목록에서 고르게' 하려면 decide() 만 바꾸면 된다. 단 신고(report_emergency)는
규칙만으로 정하고 LLM 을 기다리지 않는다.

스킬 (고정 목록)
  continue_patrol   이상 없음, 순찰 계속
  stop_and_observe  멈춰서 본다 (이동 중 영상은 흔들리고 activity 를 못 잼)
  approach          멀면(approach_if_farther) 가까이 가서 본다 (멀면 사람이 작게 찍혀 키포인트 떨림이 커짐)
  keep_observing    관찰 계속
  reposition        다른 각도로 옮겨서 다시 본다 (능동 인지: 머리·발이 카메라 쪽인 누움은 정면에서 sitting/미확정)
  report_emergency  응급 시작 (emergency_started, source=robot_camera)
  dismiss           응급 아님 → 순찰 재개, 이 자리는 한동안 무시

경로 B 규칙 (step5.md)
  순찰 중: 누움 후보(프레임 lying·후보 비율) 또는 '바닥 위 sitting/unknown' 이면서 누워도 되는 구역 밖 → stop_and_observe
  관찰 중 (정지 후 settle_sec 지나서부터 판단)
    lying 확정 + 구역 안/가구 위 → dismiss
    lying 확정 + 바닥 + 10초 동안 키포인트 거의 불변(activity=stationary, 이어서) → report_emergency
    움직임은 괜찮음의 증거가 아니다 (12/13 설계 결정 12번: 넘어져서 의식은 있는데 못 일어나는 사람이 흔하다)
      바닥 누움을 처음 본 뒤 회복 없이 cannot_get_up_sec(60초) + 움직임을 봄 → report_emergency(suspected, lying_on_floor_cannot_get_up)
      (확정 시간 합계가 아니라 '처음 본 뒤 지난 시간': 버둥대면 누움 확정이 계속 끊긴다. 12/13 Gazebo B3: 80초 중 확정 11초)
      괜찮음의 증거는 '자세 회복': 이 시점에서 누움을 본 뒤 앉음·서 있음이 recover_sec 이어짐 → dismiss
      (같은 시점에서 누움 → 앉음 '변화'만 인정. 처음부터 앉음으로 보이면 머리·발 쪽 시점 오판일 수 있어 다시 보기)
      바닥에서 움직이는 걸 봤으면 관찰 상한을 lying_observe_timeout_sec 로 늘려 위 판단을 기다린다
      (activity 를 못 정하는 누움은 예전처럼 observe_timeout_sec 마다 다시 보기 → 마지막 판단)
    후보(0.30)는 보이는데 확정(0.55)이 안 됨 → '누움 아님'과 같이 세서 reposition
    서 있음 → dismiss / 사람 놓침 → reposition (최대 횟수 넘으면 dismiss)
    누움이 아닌 상태(sitting/unknown)가 이어짐 → reposition (최대 max_repositions 번) → 그래도 아니면 dismiss
    한 자리 관찰이 observe_timeout_sec 를 넘김(누움인데 정지 여부를 못 정함 등) → reposition
      → 다시 보기도 다 썼으면 아래 '마지막 판단'
  마지막 판단 (다시 보기를 다 쓰고도 결론이 안 남: 놓침·관찰 시간 초과·누움 아님 지속) — 12/13 결정
    원칙: 애매하면 suspected 로 알리고 관제가 등급으로 거른다 (신고 누락이 오신고보다 나쁨). 증거는 시점 누적(OR)
    바닥 누움 확정(0.55)이 시점을 합쳐 suspect_lying_sec 이상 → report_emergency(suspected)
    약한 누움 후보(0.30)만 → 서로 다른 시점 cand_views_min 곳 이상에서 각각 cand_view_min_sec 이상 잡혔으면 suspected
      (물체 오검출은 보통 한 각도에서만 잡힘). 아니면 dismiss
    단 서 있음·누워도 되는 구역·자세 회복은 dismiss

VLM 보조 판단 (TEAM_SHARED/vlm_ambiguity_plan.md, 기본 꺼짐)
  robot_node 가 애매한 순간(VLM_REASONS)에만 사진 한 장을 물어 Finding.add_vlm() 으로 넣는다. 답이 없으면(None)
  결과는 지금과 완전히 같다. 비대칭 원칙: VLM 은 결론을 위험 쪽(신고·더 보기)으로만 바꾼다. 신고를 취소하지 못함.
    관찰 중 person=yes·posture=lying·바닥 → 그 시점을 약한 누움 후보로 셈 (마지막 판단의 cand_floor_views)
    lost_change_viewpoint 에서 occluded_by != none → '가려짐'으로 기록하고 다시 보기 1번 더 허용
    마지막 판단이 dismiss 로 끝나려는데 person=yes·surface=floor 를 본 적 있음 → suspected 로 올림
    다시 보기 후보 순서는 look_from 으로만 바꾼다 (geometry.look_from_rank, 실제 지점·안전은 costmap)
  YOLO 누움 후보와 VLM 이 같은 시점에서 일치 (cfg.vlm_fast_suspect, 12/21): 다시 보기 없이 바로 suspected 신고
  후보만 보이는 자세 미확정 (cfg.vlm_candidate_stop, VLM 이 켜졌을 때만. 12/19 비교 실험 10절 제안 a)
    순찰 중 후보(0.30~0.55)가 바닥에서 sitting/unknown → stop_and_observe(unclear_candidate_on_floor) + VLM 질문
    (규칙만이면 여기서 안 멈춘다: 확정 0.55 가 필요. 머리·발이 카메라 쪽 누움이 이렇게 보여 지나쳤다)
    VLM 이 '바닥에 누운(또는 자세 불명) 사람'이라 하면 → 규칙대로 관찰·다시 보기·마지막 판단
    아니라고 하거나 답을 못 받았고, 이 자리에서 YOLO 도 확정 검출·누움을 못 봤으면 → dismiss(vlm_candidate_not_fallen)
    이것은 VLM 이 만든 멈춤만 거두는 것이라 규칙만일 때(지나감)보다 덜 보지 않는다 — 비대칭 원칙 안
"""
import math
from dataclasses import dataclass

# robot_node 가 VLM 에 물어보는 순간 (정책 reason). 이 reason 이 처음 나올 때 별도 스레드로 한 번 묻는다
CAND_TRIGGER = 'unclear_candidate_on_floor'   # 후보만 보이는 자세 미확정으로 멈춤 (VLM 켜졌을 때만)
VLM_REASONS = ('unclear_posture_on_floor', 'posture_unclear_change_viewpoint', 'lost_change_viewpoint', CAND_TRIGGER)
# 마지막 판단(final_call)이 dismiss 로 끝날 때의 why. VLM 답이 하나도 없으면 노드가 이때 한 번 물어본다
FINAL_CALL_WHY = ('person_lost', 'observe_timeout', 'not_lying_after_repositions', 'person_occluded')

SKILLS = ('continue_patrol', 'stop_and_observe', 'approach', 'keep_observing', 'reposition', 'report_emergency',
          'dismiss')


@dataclass
class PolicyConfig:
    cand_conf: float = 0.30        # 순찰 중 '후보' 기준 (2단계: 후보 0.30 → 확정 0.55)
    cand_lying_ratio: float = 0.3
    settle_sec: float = 2.5        # 멈춘 뒤 이만큼은 판단 보류 (흔들린 프레임·activity 창이 비워질 때까지)
    observe_sec: float = 10.0      # 키포인트 불변 지속 시간 → 신고
    lost_sec: float = 3.0          # 사람을 이만큼 못 보면 놓침
    not_lying_sec: float = 4.0     # 누움이 아닌 상태가 이만큼 이어지면 다시 보기 / 포기
    standing_sec: float = 2.0
    max_repositions: int = 2
    approach_if_farther: float = 1.0   # 사람까지 이보다 멀면 다가가서 관찰
    max_jump: float = 0.5          # 관찰 중 사람 위치 추정이 이보다 튀면 무시 (m)
    observe_timeout_sec: float = 30.0  # 한 자리 관찰 상한 (멈춘 뒤부터, 로봇이 미끄러져 대기를 다시 해도 안 늘어남)
    moved_min_sec: float = 1.0     # activity=moving 이 이만큼 이어져야 '움직였다' (정지 시간을 처음부터 다시 셈)
    cannot_get_up_sec: float = 60.0    # 바닥 누움 확정 합계 → 움직여도 suspected (12/13 결정 12번)
    recover_sec: float = 3.0           # 누움을 본 뒤 앉음·서 있음이 이만큼 이어지면 자세 회복 → dismiss
    lying_observe_timeout_sec: float = 80.0  # 이 시점에서 바닥 누움을 봤을 때의 관찰 상한
    suspect_lying_sec: float = 10.0    # 마지막 판단: 바닥 누움 확정 시점 합계 → suspected (12/13 열린 질문: 값)
    cand_views_min: int = 2            # 마지막 판단: 약한 후보만 있을 때 필요한 시점 수
    cand_view_min_sec: float = 1.0     #   … 한 시점에서 후보로 잡힌 최소 시간 (한 프레임 튐 무시)
    vlm_fast_suspect: bool = False     # YOLO 누움 후보 + 같은 시점 VLM '바닥에 누운 사람' → 다시 보기 없이 suspected (VLM 켜졌을 때만 True)
    vlm_candidate_stop: bool = False   # 후보(0.30~0.55) + 바닥 sitting/unknown 에서도 멈춰 VLM 에 묻기 (VLM 켜졌을 때만 True)


@dataclass
class Decision:
    skill: str
    reason: str
    severity: str = 'emergency'    # report_emergency 일 때만 의미 (suspected = 정지 여부 미확인)

    def __post_init__(self):
        if self.skill not in SKILLS:
            raise ValueError(self.skill)


class Finding:
    """이상 후보 하나에 대한 관찰 기록. 관찰 단계(멈춘 뒤)의 누적 시간들을 센다."""

    def __init__(self, cfg=None):
        self.cfg = cfg or PolicyConfig()
        self.phase = 'patrol'          # patrol / observing
        self.stopped_at = None
        self.observe_started = None    # 이 자리 관찰을 시작한 시각 (restart_settle 로 안 바뀜)
        self.repositions = 0
        self.lying_floor_total = 0.0   # 이 후보에서 '바닥 누움 확정'이었던 시간 합계 (자리를 옮겨도 누적)
        self.first_position = None     # 순찰 중 처음 추정한 사람 위치 (무시 목록용)
        self.view_dirs = []            # 관찰했던 방향들 (사람 → 로봇 각도, rad). 다시 보기는 이와 다른 방향을 고른다
        self.cand_view_sec = {}        # 시점(=repositions 번호) → 바닥 누움 후보로 잡힌 시간 (약한 증거 누적)
        self.lying_seen_view = False   # 지금 시점에서 바닥 누움 확정을 본 적 있음 (start_observing 에서만 초기화)
        self.others_near_seen = False  # 관찰 중 누운 사람 곁에 다른 사람이 있었음 (로그·기록용)
        self.floor_lying_first = None  # 바닥 누움 확정을 처음 본 시각 (자리를 옮겨도 유지)
        self.moved_ever = False        # 이 후보에서 움직임을 본 적 있음 (자리를 옮겨도 유지)
        self.reset_counters()
        self.obs = {}
        self.surface = 'unknown'
        self.zone = None
        self.position = None
        self.distance = None           # 로봇 → 사람 추정 거리 (m), 노드가 채움
        self.approached = False
        self.box_cut = False           # 사람 박스가 영상 아래 끝에 잘림 (가까이 서 있으면 다리가 잘려 자세 unknown)
        self.vlm = None                # 가장 최근 VLM 답 (dict). None = 묻지 않았거나 실패 → 규칙만
        self.vlm_view = None           # 그 답을 받은 시점 번호 (repositions)
        self.vlm_floor_person = False  # 이 후보에서 VLM 이 '바닥에 사람'이라고 답한 적 있음 (시점을 옮겨도 유지)
        self.vlm_occluded = False      # VLM 이 가려짐이라고 답한 적 있음 (로그·기록용)
        self.vlm_calls = 0             # 이 후보(자리)에서 VLM 을 부른 횟수 (robot_node 가 셈, 상한 vlm_max_calls_per_spot)
        self.vlm_asked = set()         # 이미 물어본 시점 번호 (같은 시점 중복 호출 금지)
        self.vlm_pending_since = None  # 답을 기다리는 중이면 요청 시각 (monotonic)
        self.trigger = None            # 순찰 중 멈춘 이유 (decide 의 stop_and_observe/approach reason, 노드가 채움)
        self.vlm_failed = False        # 처음 시점 VLM 질문이 실패·타임아웃·못 물음 (후보 멈춤을 거둘 때 씀)
        self.yolo_seen = False         # 관찰 중 YOLO 확정 검출(0.55)을 본 적 있음 (자리를 옮겨도 유지)

    def add_vlm(self, ans, view=None):
        """VLM 답 (VlmAnswer.as_dict() 같은 dict) 하나를 넣는다. None 이면 아무것도 안 함.
        view: 사진을 찍은 시점 번호 (기본 = 지금 repositions). 답이 늦게 와도 찍은 시점의 증거로만 쓴다."""
        if not ans:
            return
        self.vlm = dict(ans)
        self.vlm_view = self.repositions if view is None else view
        if ans.get('person') == 'yes' and ans.get('surface') == 'floor':
            self.vlm_floor_person = True
        if ans.get('occluded_by', 'none') != 'none':
            self.vlm_occluded = True

    def _vlm_lying_floor(self):
        """지금 시점의 VLM 답이 '바닥에 누운 사람'인가 (다른 시점에서 받은 답은 이 시점 증거로 안 씀)."""
        v = self.vlm
        return (v is not None and self.vlm_view == self.repositions and v.get('person') == 'yes' and
                v.get('posture') == 'lying' and v.get('surface') in ('floor', 'unclear'))

    def reset_counters(self):
        self.still_sec = 0.0
        self.lying_sec = 0.0
        self.not_lying_sec = 0.0
        self.standing_sec = 0.0
        self.lost_sec = 0.0
        self.moved = False
        self.moving_sec = 0.0
        self.upright_sec = 0.0
        self._last_t = None

    def start_observing(self, now):
        """로봇이 멈췄거나(stop_and_observe) 다시 보기 지점에 도착했을 때."""
        self.phase = 'observing'
        self.stopped_at = now
        self.observe_started = now
        self.lying_seen_view = False
        self.reset_counters()

    def restart_settle(self, now):
        """관찰 중 로봇이 움직였다(오도메트리) → 흔들린 영상으로 판단하지 않게 대기부터 다시."""
        self.stopped_at = now
        self.reset_counters()

    def settled(self, now):
        return self.stopped_at is not None and now - self.stopped_at >= self.cfg.settle_sec

    def update(self, obs, now, ground=None):
        """ground: (surface, zone, position) — 이번 관찰에서 사람 박스로 계산했을 때만. None 이면 이전 값 유지."""
        self.obs = obs or {}
        if ground is not None and self._accept_ground(ground):
            self.surface, self.zone, self.position = ground[:3]
            self.box_cut = ground[3] if len(ground) > 3 else False
            if self.first_position is None:
                self.first_position = self.position
        dt = 0.0 if self._last_t is None else max(0.0, min(now - self._last_t, 1.0))
        self._last_t = now
        if self.phase != 'observing' or not self.settled(now):
            return
        o = self.obs
        floor_ok = self.surface != 'furniture' and not self.zone
        lying_hint = o.get('lying_confirmed') or (o.get('cand_lying_ratio') or 0.0) >= self.cfg.cand_lying_ratio
        # VLM 이 이 시점에서 '바닥에 누운 사람'이라고 했으면 YOLO 자세가 애매해도 후보로 셈 (위험 쪽으로만)
        lying_hint = lying_hint or self._vlm_lying_floor()
        if o.get('candidate') and lying_hint and floor_ok:
            self.cand_view_sec[self.repositions] = self.cand_view_sec.get(self.repositions, 0.0) + dt
        if o.get('detected'):
            self.yolo_seen = True
        if not o.get('detected'):
            if o.get('candidate'):
                # 후보(conf 0.30 이상)는 보이는데 확정(0.55)이 안 됨 = 이 각도에선 불확실 → 다시 보기 대상
                # (머리·발이 카메라 쪽인 누움이 정면에서 이렇게 보임)
                self.lost_sec = 0.0
                self.not_lying_sec += dt
            else:
                self.lost_sec += dt
            return
        self.lost_sec = 0.0
        # 움직임은 자세와 상관없이 센다 (움직이면 자세 판정도 흔들려 lying 확정이 잠깐 풀린다)
        act = o.get('activity')
        if act == 'moving':
            self.moving_sec += dt
            if self.moving_sec >= self.cfg.moved_min_sec:
                self.moved = True
                self.moved_ever = True
                self.still_sec = 0.0       # '10초 정지'는 이어서 세야 한다 (움직였다 멈추면 처음부터)
        elif act == 'stationary':
            self.moving_sec = 0.0
        if o.get('others_near'):
            self.others_near_seen = True
        if o.get('lying_confirmed'):
            self.lying_sec += dt
            self.not_lying_sec = 0.0
            self.upright_sec = 0.0
            if self.surface != 'furniture' and not self.zone:
                self.lying_floor_total += dt
                self.lying_seen_view = True
                if self.floor_lying_first is None:
                    self.floor_lying_first = now
            if act == 'stationary':
                self.still_sec += dt
        else:
            self.not_lying_sec += dt
            self.upright_sec = self.upright_sec + dt if o.get('posture') in ('sitting', 'standing') else 0.0
        self.standing_sec = self.standing_sec + dt if o.get('posture') == 'standing' else 0.0

    def _accept_ground(self, ground):
        """관찰 단계에서는 확정 검출(conf 0.55)이면서 기존 위치에서 max_jump 이내인 추정만 받는다.
        (다른 각도에서 본 후보 박스·오검출이 사람 위치를 엉뚱한 곳으로 덮어써서, 다시 보기 지점이 틀어진 적 있음)"""
        if self.phase == 'patrol':
            return True
        if not self.obs.get('detected'):
            return False
        pos = ground[2]
        if pos is None or self.position is None:
            return True
        return math.hypot(pos[0] - self.position[0], pos[1] - self.position[1]) <= self.cfg.max_jump

    def summary(self, now):
        """판단 정책 입력 (관찰 요약 JSON). LLM 확장 시에도 이 dict 를 그대로 넘긴다."""
        o = self.obs
        return {
            'phase': self.phase,
            'settled': self.settled(now),
            'detected': o.get('detected'),
            'candidate': bool(o.get('candidate')),
            'posture': o.get('posture', 'unknown'),
            'frame_posture': o.get('frame_posture'),
            'frame_conf': o.get('frame_conf') or 0.0,
            'lying_confirmed': bool(o.get('lying_confirmed')),
            'cand_lying_ratio': o.get('cand_lying_ratio') or 0.0,
            'activity': o.get('activity', 'unknown'),
            'observation_quality': o.get('observation_quality', 'unavailable'),
            'surface': self.surface,
            'zone': self.zone,
            'box_cut': self.box_cut,
            'distance': None if self.distance is None else round(self.distance, 2),
            'approached': self.approached,
            'still_sec': round(self.still_sec, 1),
            'lying_sec': round(self.lying_sec, 1),
            'not_lying_sec': round(self.not_lying_sec, 1),
            'standing_sec': round(self.standing_sec, 1),
            'lost_sec': round(self.lost_sec, 1),
            'moved': self.moved,
            'upright_sec': round(self.upright_sec, 1),
            'lying_seen_view': self.lying_seen_view,
            'others_near': bool(o.get('others_near')) or self.others_near_seen,
            'repositions': self.repositions,
            'observe_elapsed': 0.0 if self.observe_started is None else round(now - self.observe_started, 1),
            'lying_floor_total': round(self.lying_floor_total, 1),
            'floor_lying_elapsed': 0.0 if self.floor_lying_first is None else round(now - self.floor_lying_first, 1),
            'moved_ever': self.moved_ever,
            'cand_floor_views': sum(1 for v in self.cand_view_sec.values() if v >= self.cfg.cand_view_min_sec),
            'vlm': None if self.vlm is None else dict(self.vlm, view=self.vlm_view),
            'vlm_floor_person': self.vlm_floor_person,
            'trigger': self.trigger,
            'vlm_failed': self.vlm_failed,
            'yolo_seen': self.yolo_seen,
        }


def final_call(s, cfg, why):
    """다시 보기를 다 쓰고도 결론이 안 났을 때: 시점 누적 증거가 있으면 suspected 신고, 없으면 dismiss."""
    if s.get('lying_floor_total', 0.0) >= cfg.suspect_lying_sec:
        return Decision('report_emergency', f'lying_on_floor_unconfirmed({why})', severity='suspected')
    if s.get('cand_floor_views', 0) >= cfg.cand_views_min:
        return Decision('report_emergency', f'lying_candidate_multi_view({why})', severity='suspected')
    # VLM 보조: 규칙으로는 dismiss 인데 VLM 이 '바닥에 사람'을 본 적 있으면 suspected 로 올림 (내리지는 못함)
    if s.get('vlm_floor_person') and s.get('surface') != 'furniture' and not s.get('zone'):
        return Decision('report_emergency', f'vlm_person_on_floor({why})', severity='suspected')
    return Decision('dismiss', why)


def vlm_says_fallen(v):
    """VLM 답이 '바닥에 누운 사람(또는 자세를 모르는 사람)'인가. 후보 멈춤을 이어 갈 근거."""
    return (v.get('person') == 'yes' and v.get('posture') in ('lying', 'unclear') and
            v.get('surface') in ('floor', 'unclear'))


def lying_candidate_on_floor(s, cfg):
    """멈춰 보는 중 YOLO 가 누움 후보에 머물고(확정 아님), 위치로 구한 곳이 바닥이고, 박스가 화면 아래에 안 잘렸나."""
    return bool(s['candidate'] and not s['lying_confirmed'] and s['cand_lying_ratio'] >= cfg.cand_lying_ratio and
                s['surface'] == 'floor' and not s['zone'] and not s.get('box_cut'))


def ask_vlm_early(s, cfg):
    """자리를 옮기기 직전 한순간이 아니라, 멈춰 자리 잡으면 바로 VLM 에 물을지. 노드가 물을 때까지 매 tick 부른다
    (12/21 시뮬: 직전 한순간에만 물으면 그때 영상이 끊긴 경우 질문 없이 자리를 옮겼음)."""
    return bool(cfg.vlm_fast_suspect and s['settled'] and lying_candidate_on_floor(s, cfg))


def vlm_yolo_agree(s, cfg):
    """YOLO 는 누움 후보(0.30~0.55)에 머물고, 같은 시점 VLM 도 '바닥에 누운 사람'이라 함 → 서로 다른 두 모델이 일치.
    자리를 옮겨 더 보지 않고 suspected 로 알린다 (12/21 실물: 16cm 마네킹이 0.51 에 머물러 30초 + 이동 시간을 썼음).
    침대는 VLM 이 바닥이라고 답하므로(12/21 실측) 위치로 구한 surface·zone 이 바닥일 때만."""
    v = s.get('vlm')
    return bool(cfg.vlm_fast_suspect and v and v.get('view') == s['repositions'] and v.get('person') == 'yes' and
                v.get('posture') == 'lying' and v.get('surface') == 'floor' and
                lying_candidate_on_floor(s, cfg))


def withdraw_candidate_stop(s):
    """VLM 때문에 멈춘 후보 자리(CAND_TRIGGER)를 거둘지. 처음 시점에서 VLM 이 넘어짐이 아니라고 했거나
    답을 못 받았고, YOLO 도 확정 검출·누움을 못 봤을 때만. 그 밖에는 규칙이 정한다."""
    if s.get('trigger') != CAND_TRIGGER or s['repositions'] != 0:
        return False
    if s.get('yolo_seen') or s['lying_confirmed'] or s['lying_floor_total'] > 0 or s.get('cand_floor_views', 0):
        return False
    v = s.get('vlm')
    if v is not None and v.get('view') == 0:
        return not vlm_says_fallen(v)
    return bool(s.get('vlm_failed'))


def decide(s, cfg=None):
    cfg = cfg or PolicyConfig()
    if s['phase'] == 'patrol':
        if s['observation_quality'] == 'unavailable':
            return Decision('continue_patrol', 'no_camera')
        # 지금 프레임에 사람 후보가 보일 때만 (지난 2초의 비율만 남은 경우 멈춰 봐야 '놓침'으로 끝남)
        visible_now = s['frame_conf'] >= cfg.cand_conf
        lying_hint = visible_now and (s['lying_confirmed'] or s['cand_lying_ratio'] >= cfg.cand_lying_ratio or
                                      s['frame_posture'] == 'lying')
        # 머리·발이 카메라 쪽 누움은 정면에서 sitting/unknown 으로 보임 → 멈춰서 다시 볼 후보.
        # 단 박스가 화면 아래에 잘렸으면(가까이 선 사람의 다리가 잘림) 제외
        floor_unclear = (visible_now and bool(s['detected']) and s['posture'] in ('sitting', 'unknown') and
                         s['surface'] == 'floor' and not s.get('box_cut'))
        # VLM 이 켜졌을 때만: 후보(0.30~0.55)만 보이는 바닥 위 자세 미확정도 멈춰 VLM 에 묻는다
        cand_unclear = (cfg.vlm_candidate_stop and visible_now and not s['detected'] and
                        s.get('frame_posture') in ('sitting', 'unknown') and s['surface'] == 'floor' and
                        not s.get('box_cut'))
        if not (lying_hint or floor_unclear or cand_unclear):
            return Decision('continue_patrol', 'nothing_suspicious')
        if s['surface'] == 'furniture' or s['zone']:
            return Decision('continue_patrol', 'lying_allowed_zone')
        why = 'lying_candidate' if lying_hint else 'unclear_posture_on_floor' if floor_unclear else CAND_TRIGGER
        if s.get('distance') is not None and s['distance'] > cfg.approach_if_farther:
            return Decision('approach', why + '_far')
        return Decision('stop_and_observe', why)

    # observing
    if not s['settled']:
        return Decision('keep_observing', 'settling')
    if withdraw_candidate_stop(s):
        return Decision('dismiss', 'vlm_candidate_not_fallen')
    if s['lost_sec'] >= cfg.lost_sec:
        # 주행 중엔 후보로 봤는데 멈춘 자리에선 안 보임 = 이 각도에선 못 잡는 자세일 수 있음
        # (머리·발이 카메라 쪽 누움은 정면에서 미발견) → 다른 각도에서 다시 보기, 횟수를 넘기면 포기
        v = s.get('vlm')
        if v and v.get('view') == s['repositions'] and v.get('occluded_by', 'none') != 'none':
            # VLM: 사라진 게 아니라 가려짐 → 다시 보기를 1번 더 허용 (더 보기 = 위험 쪽)
            if s['repositions'] < cfg.max_repositions + 1:
                return Decision('reposition', 'occluded_change_viewpoint')
            return final_call(s, cfg, 'person_occluded')
        if s['repositions'] < cfg.max_repositions:
            return Decision('reposition', 'lost_change_viewpoint')
        return final_call(s, cfg, 'person_lost')
    seen = s.get('lying_seen_view', False)
    if seen and s.get('upright_sec', 0.0) >= cfg.recover_sec:
        return Decision('dismiss', 'posture_recovered')
    floor_lying = s['lying_confirmed'] and s['surface'] != 'furniture' and not s['zone']
    if floor_lying and s['still_sec'] >= cfg.observe_sec:
        return Decision('report_emergency', 'lying_on_floor_still')
    moving_on_floor = seen and s['moved']
    if s.get('moved_ever') and s.get('floor_lying_elapsed', 0.0) >= cfg.cannot_get_up_sec:
        return Decision('report_emergency', 'lying_on_floor_cannot_get_up', severity='suspected')
    # 움직이는 걸 봤으면 시점을 바꿔도 정지는 안 나온다 → 이 자리에서 회복·60초를 기다린다.
    # 정지 여부를 못 정하는 경우(activity unknown)는 예전처럼 30초마다 다시 보기 (다른 시점에서 정지 확인 → emergency)
    limit = cfg.lying_observe_timeout_sec if moving_on_floor else cfg.observe_timeout_sec
    if s.get('observe_elapsed', 0.0) >= limit:
        # 한 자리에서 너무 오래 결론을 못 냄 (누움은 보이는데 정지 여부 미확인, 검출이 끊김 등) → 시점 바꾸기
        if s['repositions'] < cfg.max_repositions:
            return Decision('reposition', 'observe_timeout_change_viewpoint')
        return final_call(s, cfg, 'observe_timeout')
    if s['lying_confirmed']:
        if s['surface'] == 'furniture' or s['zone']:
            return Decision('dismiss', 'lying_allowed_zone')
        if s['still_sec'] >= cfg.observe_sec:
            return Decision('report_emergency', 'lying_on_floor_still')
        return Decision('keep_observing', 'lying_watch_stillness')
    if moving_on_floor:
        # 바닥에서 움직이던 사람: 일어나는 중(unknown)·잠깐 서 있음은 자세 회복(recover_sec)이나 관찰 상한으로 정한다
        return Decision('keep_observing', 'lying_seen_watch_recovery')
    if s['standing_sec'] >= cfg.standing_sec and not seen:
        # 누움을 본 자리에서 일어선 것은 '자세 회복'(recover_sec)으로 따로 판단
        return Decision('dismiss', 'standing')
    if s['not_lying_sec'] >= cfg.not_lying_sec:
        if vlm_yolo_agree(s, cfg):
            return Decision('report_emergency', 'vlm_yolo_lying_on_floor', severity='suspected')
        if s['repositions'] < cfg.max_repositions:
            return Decision('reposition', 'posture_unclear_change_viewpoint')
        return final_call(s, cfg, 'not_lying_after_repositions')
    return Decision('keep_observing', 'waiting_posture')

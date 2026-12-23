"""응급 중 흐름 (ROS 무관, Step 6): 접근 → 정차 → 사람 확인 → (못 찾으면) 360° 탐색 → 다른 접근점 → 미발견.

robot_node 가 0.2초마다 step() 을 부르고, 돌려받은 '행동' 목록을 실행한다. 이 모듈은 이동·회전·이벤트를 직접 하지 않는다.
    ('go_to', x, y, yaw)       NAV2 로 이동
    ('spin', w)                제자리 회전 (cmd_vel 각속도 w)
    ('stop',)                  회전 멈춤
    ('event', type, fields)    이벤트 전송 (fields: evidence / detail / target)
    ('found', position)        사람 확인 — 노드가 사진 촬영을 시작

    경로 A (좌표만 앎):  approaching ──arrived──▶ looking ──사람 확인──▶ found
                            │ nav_failed → 다음 접근점 (다 실패하면 이 자리에서 looking)
                         looking 에서 못 찾음 → spinning(360°) → alt(반경 1m 접근점 2곳, 각자 looking) → not_found
    경로 B (이미 보고 있음): start ──바로──▶ found (person_found 에 관찰 근거)
    활동 미감지 (좌표 없음, check_resident): room_going ──▶ looking ──못 찾음──▶ spinning ──▶ 다음 방 …
                            │ 사람 보임 → 그 사람 바닥 투영 좌표로 경로 A 접근(approaching) → found
                            └ 모든 방을 봐도 없음 → not_found (detail.checked_rooms)
    found 뒤 자세가 바뀌어 일정 시간 이어지면 assessment_updated.
"""
import math
from dataclasses import dataclass


@dataclass
class EmergencyConfig:
    approach_dist: float = 0.7     # 대상 좌표에서 정차할 거리 (m)
    alt_dist: float = 1.0          # 사람이 안 보일 때 다른 접근점 반경
    alt_count: int = 2             # 다른 접근점 수
    max_approach_tries: int = 3    # 첫 접근점 후보를 몇 곳까지 시도 (nav_failed 마다 다음)
    settle_sec: float = 1.5        # 정차 후 판단 보류 (흔들린 영상)
    look_sec: float = 4.0          # 한 자리에서 사람을 찾는 시간
    found_frames: int = 3          # 확정 검출이 연속 이만큼이면 사람 확인
    person_conf: float = 0.55
    spin_speed: float = 0.5        # 360° 탐색 각속도 rad/s
    spin_timeout_factor: float = 1.6   # 2π/spin_speed × 이만큼 지나면 회전 끝 (미끄러짐 대비)
    assess_sec: float = 3.0        # 확인 뒤 자세가 바뀐 채 이만큼 이어지면 assessment_updated
    upgrade_sec: float = 10.0      # 확인 뒤 바닥 누움 + 정지(로봇도 정지)가 이만큼 → ('upgrade',) (suspected → emergency)
    upgrade_ratio: float = 0.7     # 최근 upgrade_sec 창에서 이 비율 이상이 '바닥 누움 + 정지'면 격상 (12/14: 비전 흔들림 흡수,
                                   # 비전 낙상 필터의 '2초 중 70%'와 같은 방식)
    dark_ratio: float = 0.5        # 찾아본 시간 중 이 비율 넘게 어두웠으면 person_not_found 이유 = too_dark (12/13 결정 3번)


def evidence_from(obs, surface='unknown'):
    """관찰 → evidence {posture, surface, activity, voice_response}. 음성 응답은 아직 없음(unknown)."""
    o = obs or {}
    return {'posture': o.get('posture') or 'unknown', 'surface': surface or 'unknown',
            'activity': o.get('activity') or 'unknown', 'voice_response': 'unknown'}


class EmergencyFlow:
    def __init__(self, target, known_person=False, cfg=None, known_evidence=None, rooms_plan=None):
        """rooms_plan: 활동 미감지 탐색일 때 [(방 이름, (x, y, yaw 또는 None)), ...] 둘러볼 순서. target 은 None."""
        self.cfg = cfg or EmergencyConfig()
        self.rooms_left = list(rooms_plan or [])
        self.room_mode = bool(self.rooms_left)  # 방을 차례로 둘러보는 중 (사람을 보면 False → 경로 A 접근)
        self.room = None                     # 지금 둘러보는 방
        self.checked_rooms = []              # 다 둘러봤는데 사람이 없던 방
        self.known_evidence = known_evidence   # 경로 B: 신고 근거(10초 관찰). 지금 한 프레임보다 믿을 만함
        self.target = target                 # 대상 좌표 (경로 A: 명령 좌표, 경로 B: 사람 추정 위치)
        self.known = known_person
        self.phase = 'start'
        self.goals = []                      # 남은 접근점 후보
        self.tries = 0
        self.alt_left = None                 # 다른 접근점 목록 (spin 뒤 채움)
        self.spun = False
        self.look_start = None
        self.hits = 0
        self.spin_start = None
        self.spin_yaw = 0.0
        self._last_yaw = None
        self.person_pos = None
        self.reported = None                 # 마지막으로 보낸 evidence
        self._assess_since = None
        self.visited = []                    # 사람을 찾아본 자리들 (로그용)
        self.still_lying_sec = 0.0           # 확인 뒤 바닥 누움 + 정지 누적 (격상 판단)
        self._still_hist = []                # 격상 판단 창: (t, dt, 조건 충족 여부)
        self._found_t = None
        self.upgraded = False
        self._last_t = None
        self.search_ticks = 0                # 사람을 찾아본(looking·spinning) tick 수
        self.dark_ticks = 0                  # 그중 영상이 너무 어두웠던 tick 수

    # ------------------------------------------------------------------
    def step(self, now, *, nav_state, obs, pose, pick, ground=None, still_floor_lying=False):
        """nav_state: idle/moving/arrived/failed, obs: 비전 관찰 dict, pose: (x, y, yaw) 또는 None,
        pick(target, dist, n, avoid) → 접근점 후보 [(x, y, yaw)] (costmap 상 빈 곳, 가까운 순, avoid 근처 제외),
        ground: (surface, position) — 이번 관찰의 사람 바닥 투영 (없으면 None).
        still_floor_lying: 이번 tick 에 '바닥(구역 밖) 누움 확정 + activity 정지 + 로봇 정지' 인지 (노드가 계산)."""
        c = self.cfg
        acts = []
        dt = 0.0 if self._last_t is None else max(0.0, min(now - self._last_t, 1.0))
        self._last_t = now
        surface, gpos = ground if ground else ('unknown', None)
        if self.phase in ('looking', 'spinning'):
            self.search_ticks += 1
            self.dark_ticks += bool((obs or {}).get('too_dark'))
        if self.phase == 'start':
            if self.room_mode:
                return self._next_room(acts)
            if self.known:
                return self._found(obs, surface, gpos or self.target, acts)
            self.goals = list(pick(self.target, c.approach_dist, c.max_approach_tries, ()))
            return self._next_goal(acts, 'approaching')

        if self.phase == 'room_going':
            if nav_state in ('arrived', 'failed', 'idle'):   # 못 가도 그 자리에서라도 둘러본다
                return self._start_looking(now, acts)
            return acts

        if self.phase in ('approaching', 'alt_approaching'):
            if nav_state == 'arrived':
                acts.append(('event', 'arrived', {}))          # detail 은 명세대로 null (12/13 합의 메모)
                return self._start_looking(now, acts)
            if nav_state in ('failed', 'idle'):
                acts.append(('event', 'nav_failed', {}))
                if self.phase == 'approaching' and self.goals:
                    return self._next_goal(acts, 'approaching')
                if self.phase == 'alt_approaching' and self.alt_left:
                    return self._next_alt(acts)
                return self._start_looking(now, acts)       # 갈 수 없으면 이 자리에서라도 찾아봄
            return acts

        if self.phase == 'looking':
            if now - self.look_start < c.settle_sec:
                return acts
            if self._hit(obs):
                if self.room_mode and gpos is not None:
                    return self._approach_seen(gpos, acts, pick)
                if gpos is None and self.target is None and pose is not None:
                    # 방 탐색 중 바닥 좌표를 못 구함(침대 위 사람은 박스 아래점이 수평선 위) → 로봇 앞 1m 로 추정
                    gpos = (pose[0] + math.cos(pose[2]), pose[1] + math.sin(pose[2]))
                self.room_mode = False
                return self._found(obs, surface, gpos, acts)
            if now - self.look_start >= c.settle_sec + c.look_sec:
                if pose is not None:
                    self.visited.append((round(pose[0], 2), round(pose[1], 2)))
                if not self.spun:
                    self.spun = True
                    self.phase, self.spin_start, self.spin_yaw = 'spinning', now, 0.0
                    self._last_yaw = pose[2] if pose else None
                    acts.append(('spin', c.spin_speed))
                    return acts
                return self._after_spot(now, acts, pick)
            return acts

        if self.phase == 'spinning':
            if pose is not None and self._last_yaw is not None:
                d = math.atan2(math.sin(pose[2] - self._last_yaw), math.cos(pose[2] - self._last_yaw))
                self.spin_yaw += abs(d)
            self._last_yaw = pose[2] if pose else self._last_yaw
            if (obs or {}).get('frame_conf') is not None and obs['frame_conf'] >= c.person_conf:
                acts.append(('stop',))                    # 사람이 화면에 들어옴 → 멈춰서 확인
                return self._start_looking(now, acts)
            limit = 2 * math.pi / c.spin_speed * c.spin_timeout_factor
            if self.spin_yaw >= 2 * math.pi or now - self.spin_start >= limit:
                acts.append(('stop',))
                return self._after_spot(now, acts, pick)
            acts.append(('spin', c.spin_speed))
            return acts

        if self.phase == 'found':
            self._watch_assessment(now, obs, surface, acts)
            # 12/13 결정: 로봇이 직접 바닥 누움 + 10초 정지를 확인하면 emergency 로 (경로 A, 경로 B suspected 공통).
            # 노드는 지금 severity 가 suspected 일 때만 assessment_updated 를 보낸다
            if self._found_t is None:
                self._found_t = now
            self._still_hist.append((now, dt, bool(still_floor_lying)))
            self._still_hist = [h for h in self._still_hist if h[0] > now - c.upgrade_sec]
            total = sum(h[1] for h in self._still_hist)
            self.still_lying_sec = sum(h[1] for h in self._still_hist if h[2])   # 로그용: 창 안 충족 시간
            full = now - self._found_t >= c.upgrade_sec - 1e-6
            if not self.upgraded and full and total > 0 and self.still_lying_sec / total >= c.upgrade_ratio:
                self.upgraded = True
                acts.append(('upgrade', evidence_from(obs, surface if surface != 'unknown' else 'floor')))
            return acts
        return acts                                       # not_found: 관제 해제(end_emergency) 기다림

    # ------------------------------------------------------------------
    def too_dark(self):
        return self.search_ticks > 0 and self.dark_ticks / self.search_ticks > self.cfg.dark_ratio

    def _hit(self, obs):
        o = obs or {}
        ok = bool(o.get('detected')) and (o.get('confidence') or 0.0) >= self.cfg.person_conf
        self.hits = self.hits + 1 if ok else 0
        return self.hits >= self.cfg.found_frames

    def _next_goal(self, acts, phase):
        if not self.goals:
            # 후보가 하나도 없음(costmap 정보 없음 등) → 대상 좌표로 직접 (NAV2 가 가까운 곳에서 멈추거나 실패)
            self.goals = [(self.target[0], self.target[1], None)]
            self.tries = self.cfg.max_approach_tries
        g = self.goals.pop(0)
        self.tries += 1
        self.phase = phase
        acts.append(('go_to', g[0], g[1], g[2]))
        return acts

    def _next_alt(self, acts):
        g = self.alt_left.pop(0)
        self.phase = 'alt_approaching'
        acts.append(('go_to', g[0], g[1], g[2]))
        return acts

    def _start_looking(self, now, acts):
        self.phase, self.look_start, self.hits = 'looking', now, 0
        return acts

    def _next_room(self, acts):
        self.room, g = self.rooms_left.pop(0)
        self.spun, self.phase = False, 'room_going'
        acts.append(('go_to', g[0], g[1], g[2]))
        return acts

    def _approach_seen(self, gpos, acts, pick):
        """방을 둘러보다 사람을 봄 → 그 위치를 목표로 경로 A 와 같은 접근 (도착 → looking → found)."""
        self.room_mode, self.target, self.spun = False, tuple(gpos[:2]), False
        self.goals = list(pick(self.target, self.cfg.approach_dist, self.cfg.max_approach_tries, ()))
        return self._next_goal(acts, 'approaching')

    def _not_found(self, acts):
        self.phase = 'not_found'
        # 찾아본 자리(visited)·회전(spun)은 로봇 로그에만. 어두워서 못 본 것은 '사람 없음'이 아니므로 이유를 붙인다
        detail = {}
        if self.too_dark():
            detail['reason'] = 'too_dark'
        if self.checked_rooms or self.room is not None:   # 활동 미감지 탐색 (interface G절)
            detail['checked_rooms'] = list(self.checked_rooms)
        acts.append(('event', 'person_not_found', {'detail': detail} if detail else {}))
        return acts

    def _after_spot(self, now, acts, pick):
        """한 자리에서 못 찾음 → (방 탐색이면) 다음 방 / 다른 접근점(반경 alt_dist) → 다 돌았으면 person_not_found."""
        if self.room_mode:
            self.checked_rooms.append(self.room)
            if self.rooms_left:
                return self._next_room(acts)
            return self._not_found(acts)
        if self.alt_left is None:
            self.alt_left = list(pick(self.target, self.cfg.alt_dist, self.cfg.alt_count, list(self.visited)))
        if self.alt_left:
            return self._next_alt(acts)
        return self._not_found(acts)

    def _found(self, obs, surface, position, acts):
        self.phase = 'found'
        self.person_pos = position or self.target
        ev = evidence_from(obs, surface)
        if self.known and self.known_evidence and (ev['posture'] == 'unknown' or not (obs or {}).get('detected')):
            ev = dict(self.known_evidence)        # 경로 B: 지금 프레임이 애매하면 신고 근거 그대로
        self.reported = ev
        acts.append(('event', 'person_found', {'evidence': self.reported,
                                               'target': self.person_pos}))
        acts.append(('found', self.person_pos))
        return acts

    def _watch_assessment(self, now, obs, surface, acts):
        """확인 뒤 자세가 바뀌어(예: lying → standing) assess_sec 이어지면 assessment_updated 한 번."""
        o = obs or {}
        if not o.get('detected'):
            self._assess_since = None
            return
        cur = evidence_from(o, surface if surface != 'unknown' else self.reported['surface'])
        changed = cur['posture'] != self.reported['posture'] and cur['posture'] != 'unknown'
        if not changed:
            self._assess_since = None
            return
        if self._assess_since is None:
            self._assess_since = now
        elif now - self._assess_since >= self.cfg.assess_sec:
            self.reported = cur
            self._assess_since = None
            acts.append(('event', 'assessment_updated', {'evidence': cur}))


# ---------------------------------------------------------------------------------------------------------------
@dataclass
class PhotoConfig:
    extra_max: int = 2             # 시점 바꾸기 최대 자리 수 (12/13 결정: 2곳·60초. 명세 추가 사진 최대 3장 안)
    total_sec: float = 60.0        # 촬영 전체 상한 (사람 확인부터)
    first_wait_sec: float = 6.0    # 첫 자리에서 얼굴 보이는 사진을 기다리는 시간
    spot_wait_sec: float = 5.0     # 추가 각도 자리에서 사진을 기다리는 시간
    settle_sec: float = 1.0        # 도착 직후 흔들린 영상 버림
    angles_deg: tuple = (90.0, -90.0, 180.0)   # 첫 시점 기준 추가 각도 (목표 90° 간격)
    dists: tuple = (0.7, 0.5)      # 각 각도에서 시도할 거리 (빈 곳이 없으면 근접 = 전신 포기)
    angle_offsets_deg: tuple = (0.0, 30.0, -30.0)   # 목표 각도가 막혔을 때 비켜 볼 각도
    hold_sec: float = 0.0          # suspected 면 시점 바꾸기 전에 제자리에서 이만큼 지켜봄 (격상 판단이 먼저, 12/14)


class PhotoSession:
    """사람 확인 뒤 사진 촬영 (Step 6, ROS 무관). 업로드는 노드가 한다.

    frame: 최근 사진 후보 {'jpeg', 'conf', 'bbox', 'face_ok', 'stamp', 'detected'} 또는 None (사람 확정 검출 프레임만)
    행동: ('go_to', x, y, yaw) / ('upload', frame) / ('event', 'capture_done', {'detail': {...}}) / ('done',)

    첫 유효 사진 = 사람 확정 검출 + 얼굴 키포인트(코·눈·귀). 얼굴이 안 보이는 자세(엎드림, 머리가 반대쪽)면
    첫 자리에서 first_wait_sec 기다린 끝에 얼굴 없는 최고 신뢰도 사진이라도 올린다 (관제가 상황을 볼 수 있게 —
    capture_done 의 face_photos·reason 으로 구분). 추가 각도 자리는 사람만 보이면 찍는다.

    12/13 결정: 시점 바꾸기는 '목적이 있을 때만' — severity 가 suspected 이거나 얼굴 사진이 아직 없을 때. 최대 2곳·60초.
    끝나면 가장 잘 보인 자리(얼굴 보인 자리 우선, 그중 conf 최고)로 돌아가 영상을 유지한다 (관제가 그 화면으로 판단).
    """

    def __init__(self, person, view_from, start, cfg=None):
        self.cfg = cfg or PhotoConfig()
        self.person = person
        self.view0 = math.atan2(view_from[1] - person[1], view_from[0] - person[0]) if view_from else 0.0
        self.start = start
        self.phase = 'first'               # first → moving → waiting → ... → done
        self.spot_start = start
        self.best = None                   # 이 자리에서 본 최고 신뢰도 프레임 (얼굴 없을 때 대신 올림)
        self.uploaded = 0
        self.face_photos = 0
        self.extra_tried = 0
        self.skipped = []                  # 갈 수 없었던 각도
        self.angles = list(self.cfg.angles_deg)
        self.reason = None
        self.best_spot = None              # ((얼굴, conf), (x, y, yaw)) 가장 잘 보인 로봇 자리
        self.pose = None
        self.severity = 'suspected'

    def step(self, now, *, nav_state, frame, pick_at, pose=None, severity='suspected'):
        """pick_at(person, theta, dists) → (x, y, yaw) 또는 None (costmap 상 안전한 점이 없음).
        pose: 지금 로봇 자리 (가장 잘 보인 자리 기억용), severity: 지금 사고 등급 (emergency + 얼굴 사진 있으면 안 움직임)."""
        c = self.cfg
        acts = []
        self.pose, self.severity = pose, severity
        if self.phase == 'done':
            return acts
        if self.phase == 'returning':
            if nav_state in ('arrived', 'failed', 'idle'):
                self.phase = 'done'
                acts.append(('done',))
            return acts
        if now - self.start >= c.total_sec:
            if self.phase == 'waiting' or self.phase == 'first':
                self._take_best(acts)
            return self._finish(acts, 'time_limit')
        if self.phase in ('first', 'waiting'):
            if now - self.spot_start < (0.0 if self.phase == 'first' else c.settle_sec):
                return acts
            if frame is not None and frame.get('detected'):
                self._note_spot(frame)
                # 첫 사진은 얼굴 키포인트가 보여야 유효 (명세). 추가 각도는 사람만 보이면 바로 (시간 상한 60초)
                if frame.get('face_ok') or self.phase == 'waiting':
                    self._upload(frame, acts)
                    return self._next_spot(now, acts, pick_at)
                if self.best is None or frame['conf'] > self.best['conf']:
                    self.best = frame
            wait = c.first_wait_sec if self.phase == 'first' else c.settle_sec + c.spot_wait_sec
            if now - self.spot_start >= wait:
                self._take_best(acts)
                return self._next_spot(now, acts, pick_at)
            return acts
        if self.phase == 'holding':
            if self.severity == 'emergency' or now - self.start >= c.hold_sec:
                return self._next_spot(now, acts, pick_at)
            return acts
        if self.phase == 'moving':
            if nav_state == 'arrived':
                self.phase, self.spot_start, self.best = 'waiting', now, None
            elif nav_state in ('failed', 'idle'):
                self.skipped.append('nav_failed')
                return self._next_spot(now, acts, pick_at)
        return acts

    def abort(self, reason):
        """응급 종료 등으로 중단 → capture_done 행동 (이미 끝났으면 빈 목록). 복귀 이동은 하지 않는다."""
        if self.phase in ('done', 'returning'):
            self.phase = 'done'
            return []
        return self._finish([], reason, go_back=False)

    def _note_spot(self, frame):
        if self.pose is None:
            return
        score = (bool(frame.get('face_ok')), frame.get('conf') or 0.0)
        if self.best_spot is None or score > self.best_spot[0]:
            self.best_spot = (score, tuple(self.pose))

    def _take_best(self, acts):
        if self.best is not None:
            self._upload(self.best, acts)
        self.best = None

    def _upload(self, frame, acts):
        self.uploaded += 1
        self.face_photos += 1 if frame.get('face_ok') else 0
        acts.append(('upload', frame))

    def _next_spot(self, now, acts, pick_at):
        c = self.cfg
        if self.severity == 'emergency' and self.face_photos > 0:
            return self._finish(acts, None)          # 이미 확정 + 얼굴 사진 있음 → 움직일 이유 없음
        if self.severity != 'emergency' and now - self.start < c.hold_sec and self.extra_tried == 0:
            self.phase = 'holding'                   # 먼저 제자리에서 지켜봄 (바닥 누움 + 정지 10초 → 격상)
            return acts
        while self.angles and self.extra_tried < c.extra_max:
            a = self.angles.pop(0)
            self.extra_tried += 1
            g = None
            for off in c.angle_offsets_deg:        # 목표 각도가 막히면 ±30° 까지 (좁은 아레나: 벽 모서리 쪽 사람)
                g = pick_at(self.person, self.view0 + math.radians(a + off), c.dists)
                if g is not None:
                    break
            if g is None:
                self.skipped.append(f'{a:+.0f}deg_blocked')
                continue
            self.phase, self.best = 'moving', None
            acts.append(('go_to', g[0], g[1], g[2]))
            return acts
        return self._finish(acts, None)

    def _finish(self, acts, reason, go_back=True):
        if reason is None:
            if self.uploaded == 0:
                reason = 'person_not_visible'
            elif self.face_photos == 0:
                reason = 'face_not_visible'
            elif self.skipped:
                reason = 'some_angles_unsafe'
        self.phase, self.reason = 'done', reason
        # 명세: 실제 장수·실패 사유만 (12/13 합의 메모). 얼굴 사진 수·막힌 각도는 로봇 로그에만
        acts.append(('event', 'capture_done', {'detail': {'total': self.uploaded, 'reason': reason}}))
        if go_back and self.best_spot is not None and self.pose is not None:
            bx, by, byaw = self.best_spot[1]
            if math.hypot(bx - self.pose[0], by - self.pose[1]) > 0.15:
                self.phase = 'returning'                 # 가장 잘 보인 자리로 돌아가 영상 유지
                acts.append(('go_to', bx, by, byaw))
                return acts
        acts.append(('done',))
        return acts

"""복약 배달 상태기계 모듈 (ROS 무관 순수 파이썬).

독 정차 상태에서 deliver_medication 명령을 접수한 뒤:
    (독 이탈) ──▶ 할머니 자리 0.7m 앞 접근점 이동(approaching)
                    ├── 주행 후보 모두 실패 ──▶ state='aborted', ('done',)
                    └── 도착(arrived) ──▶ 사람 확인(looking)
                                            ├── 사람 확인 ──▶ ('say', 클립키), state='delivered'
                                            │                  ──▶ 15초 대기(waiting) ──▶ ('done',)
                                            └── 미발견 ──▶ 제자리 360° 1회(spinning)
                                                            ├── 회전 중 발견 ──▶ ('stop',), looking
                                                            └── 회전 끝 미발견 ──▶ ('stop',), state='person_not_seen', ('done',)

응급 인터럽트(abort):
    - state == 'delivering' (전달 확정 전) 일 때만 state='aborted' 로 전환한다.
    - 이미 'delivered' 가 확정된 뒤(15초 대기 중 또는 복귀 중)에는 응급이 생겨도 'delivered' 를 덮어쓰지 않는다.

노드(robot_node.py)는 0.2초마다 step() 을 호출하고 돌려받은 행동 목록만 실행한다:
    ('go_to', x, y, yaw)   NAV2 로 접근점 이동
    ('spin', w)            제자리 회전 (cmd_vel angular.z = w)
    ('stop',)              회전 정지
    ('say', clip)          복약 음성 클립 키 발행 (Pi 의 tb3_pi speech_node 가 WAV 재생)
    ('done',)              배달 흐름 종료 (노드는 mode=idle 유지 → _go_dock 으로 독 복귀)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable


MEDICATION_STATES = ('delivering', 'delivered', 'person_not_seen', 'aborted')


def _at_least(val: float, target: float) -> bool:
    """0.2초 주기 부동소수점 누적 오차를 흡수한 이상(>=) 비교."""
    return val >= target or math.isclose(val, target, rel_tol=0.0, abs_tol=1e-9)


@dataclass
class MedicationConfig:
    """복약 배달 상태기계 설정값 (기본값은 config/robot.yaml 과 맞춤)."""

    approach_dist: float = 0.7         # 할머니 자리에서 정차할 거리 (m)
    max_approach_tries: int = 3        # 접근점 후보 최대 시도 수 (모두 실패 시 aborted)
    settle_sec: float = 1.5            # 도착·회전 정지 후 흔들린 영상 판단 보류 시간 (s)
    look_sec: float = 4.0              # 한 자리에서 사람을 찾는 시간 (s)
    found_frames: int = 3              # 사람 확인에 필요한 연속 검출 tick 수
    person_conf: float = 0.55          # 사람 검출 최소 확신도
    spin_speed: float = 0.5            # 미발견 시 제자리 360° 탐색 각속도 (rad/s)
    spin_timeout_factor: float = 1.6   # 2π / spin_speed × 이 값 경과 시 회전 종료로 간주
    wait_sec: float = 15.0             # 음성 전달(delivered) 뒤 약을 꺼내 가길 기다리는 시간 (s)
    voice_clip: str = 'med_reminder'   # 사람 확인 시 /tb3/speech 로 발행할 음성 클립 키


class MedicationFlow:
    """복약 배달 1회 흐름 상태기계."""

    def __init__(
        self,
        command_id: str,
        target: tuple[float, float],
        cfg: MedicationConfig | None = None,
        *,
        wait_undock: bool = False,
    ) -> None:
        self.command_id: str = command_id
        self.target: tuple[float, float] = (float(target[0]), float(target[1]))
        self.cfg: MedicationConfig = cfg if cfg is not None else MedicationConfig()
        self.state: str = 'delivering'
        self.reason: str | None = None
        self.phase: str = 'undocking' if wait_undock else 'start'
        self.goals: list[tuple[float, float, float | None]] = []
        self.tries: int = 0
        self.spun: bool = False
        self.look_start: float | None = None
        self.hits: int = 0
        self.spin_start: float | None = None
        self.spin_yaw: float = 0.0
        self._last_yaw: float | None = None
        self.wait_start: float | None = None

    @property
    def done(self) -> bool:
        """배달 흐름 종료 여부 (종료 후에도 to_heartbeat() 값은 다음 배달까지 유지)."""
        return self.phase == 'done'

    def to_heartbeat(self) -> dict[str, str]:
        """heartbeat medication 필드 값."""
        return {'command_id': self.command_id, 'state': self.state}

    def on_undocked(self) -> None:
        """독 후진 이탈이 끝났을 때 호출되어 접근 이동을 시작할 수 있게 한다."""
        if self.phase == 'undocking':
            self.phase = 'start'

    def abort(self, reason: str = 'emergency') -> list[tuple]:
        """응급 인터럽트 등으로 배달을 중단한다. delivered 이후에는 state 를 덮어쓰지 않는다."""
        was_spinning = self.phase == 'spinning'
        if self.state == 'delivering':
            self.state = 'aborted'
            self.reason = reason
        if self.phase == 'done':
            return []
        self.phase = 'done'
        return [('stop',)] if was_spinning else []

    def step(
        self,
        now: float,
        *,
        nav_state: str,
        obs: dict | None = None,
        detected: bool | None = None,
        pose: tuple[float, float, float] | None = None,
        pick: Callable | None = None,
        spin_done: bool = False,
    ) -> list[tuple]:
        """한 주기 판단을 수행하고 행동 목록을 반환한다.

        nav_state: 'idle' | 'moving' | 'arrived' | 'failed'
        obs: /person_observation dict (또는 테스트에서 detected bool 을 직접 전달 가능)
        pose: (x, y, yaw) 또는 None (제자리 360° 회전 누적 각도 계산용)
        pick(target, dist, n, avoid) -> [(x, y, yaw), ...] 접근점 후보 함수
        spin_done: 외부에서 회전 완료 여부를 직접 줄 때 True
        """
        if self.phase in ('undocking', 'done'):
            return []

        c = self.cfg
        acts: list[tuple] = []

        if self.phase == 'start':
            if pick is not None:
                self.goals = list(pick(self.target, c.approach_dist, c.max_approach_tries, ()))
            else:
                self.goals = []
            return self._next_goal(acts)

        if self.phase == 'approaching':
            if nav_state == 'arrived':
                return self._start_looking(now, acts)
            if nav_state in ('failed', 'idle'):
                if self.goals:
                    return self._next_goal(acts)
                return self._abort_nav(acts)
            return acts

        if self.phase == 'looking':
            assert self.look_start is not None
            if not _at_least(now - self.look_start, c.settle_sec):
                return acts
            if self._hit(obs, detected):
                self.state = 'delivered'
                self.phase = 'waiting'
                self.wait_start = now
                acts.append(('say', c.voice_clip))
                return acts
            if _at_least(now - self.look_start, c.settle_sec + c.look_sec):
                if not self.spun:
                    self.spun = True
                    self.phase = 'spinning'
                    self.spin_start = now
                    self.spin_yaw = 0.0
                    self._last_yaw = pose[2] if pose is not None else None
                    acts.append(('spin', c.spin_speed))
                    return acts
                return self._finish_not_seen(acts)
            return acts

        if self.phase == 'spinning':
            assert self.spin_start is not None
            if pose is not None and self._last_yaw is not None:
                d = math.atan2(math.sin(pose[2] - self._last_yaw), math.cos(pose[2] - self._last_yaw))
                self.spin_yaw += abs(d)
            self._last_yaw = pose[2] if pose is not None else self._last_yaw
            if self._seen_in_frame(obs, detected):
                acts.append(('stop',))
                return self._start_looking(now, acts)
            limit = 2.0 * math.pi / c.spin_speed * c.spin_timeout_factor
            if spin_done or _at_least(self.spin_yaw, 2.0 * math.pi) or _at_least(now - self.spin_start, limit):
                acts.append(('stop',))
                return self._finish_not_seen(acts)
            acts.append(('spin', c.spin_speed))
            return acts

        if self.phase == 'waiting':
            assert self.wait_start is not None
            if _at_least(now - self.wait_start, c.wait_sec):
                self.phase = 'done'
                acts.append(('done',))
            return acts

        return acts

    # ------------------------------------------------------------------ 내부 도우미
    def _hit(self, obs: dict | None, detected: bool | None) -> bool:
        if detected is not None:
            ok = bool(detected)
        else:
            o = obs or {}
            conf = o.get('confidence')
            ok = bool(o.get('detected')) and (conf is None or conf >= self.cfg.person_conf)
        self.hits = self.hits + 1 if ok else 0
        return self.hits >= self.cfg.found_frames

    def _seen_in_frame(self, obs: dict | None, detected: bool | None) -> bool:
        if detected is not None:
            return bool(detected)
        o = obs or {}
        if o.get('frame_conf') is not None:
            return float(o['frame_conf']) >= self.cfg.person_conf
        conf = o.get('confidence')
        return bool(o.get('detected')) and (conf is None or conf >= self.cfg.person_conf)

    def _next_goal(self, acts: list[tuple]) -> list[tuple]:
        if not self.goals:
            if self.tries == 0:
                # 접근점 후보가 아직 없으면(costmap 수신 전 등) 대상 좌표로 1회 시도
                self.goals = [(self.target[0], self.target[1], None)]
                self.tries = self.cfg.max_approach_tries
            else:
                return self._abort_nav(acts)
        g = self.goals.pop(0)
        self.tries += 1
        self.phase = 'approaching'
        acts.append(('go_to', g[0], g[1], g[2]))
        return acts

    def _start_looking(self, now: float, acts: list[tuple]) -> list[tuple]:
        self.phase = 'looking'
        self.look_start = now
        self.hits = 0
        return acts

    def _finish_not_seen(self, acts: list[tuple]) -> list[tuple]:
        self.state = 'person_not_seen'
        self.phase = 'done'
        acts.append(('done',))
        return acts

    def _abort_nav(self, acts: list[tuple]) -> list[tuple]:
        self.state = 'aborted'
        self.reason = 'nav_failed'
        self.phase = 'done'
        acts.append(('done',))
        return acts

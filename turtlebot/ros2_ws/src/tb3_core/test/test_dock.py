"""독 진입·이탈 판단 모듈(tb3_core.dock) 단위 테스트 (ROS 불필요)."""
from __future__ import annotations

import math

import pytest

from tb3_core.dock import DockConfig, DockController, front_min


class SimWorld:
    """명령 속도를 적분하고 정면 벽 위치·라이다 최소 측정 거리·전후진 물리 막힘을 흉내 내는 시뮬 헬퍼."""

    def __init__(
        self,
        *,
        s0: float = 0.0,
        yaw: float = 0.0,
        origin: tuple[float, float] = (0.0, 0.0),
        wall_s: float | None = 0.45,
        lidar_min_range: float = 0.0,
        forward_block_s: float | None = None,
        clear_block_on_retreat: bool = False,
        backward_block_s: float | None = None,
        speed_scale: float = 1.0,
    ) -> None:
        self.s = s0
        self.yaw = yaw
        self.origin = origin
        self.wall_s = wall_s
        self.lidar_min_range = lidar_min_range
        self.forward_block_s = forward_block_s
        self.clear_block_on_retreat = clear_block_on_retreat
        self.backward_block_s = backward_block_s
        self.speed_scale = speed_scale
        self.odom_v = 0.0
        self.states: list[str] = []
        self.cmds: list[tuple[float, float]] = []

    def xy(self) -> tuple[float, float]:
        return (
            self.origin[0] + self.s * math.cos(self.yaw),
            self.origin[1] + self.s * math.sin(self.yaw),
        )

    def front(self) -> float | None:
        if self.wall_s is None:
            return None
        d = self.wall_s - self.s
        if d < self.lidar_min_range:
            return None
        return max(0.01, d)

    def run(self, ctrl: DockController, *, t0: float = 0.0, dt: float = 0.1, max_steps: int = 600) -> float:
        t = t0
        for step_idx in range(max_steps):
            t = t0 + step_idx * dt
            v_cmd, w_cmd = ctrl.step(t, self.front(), self.odom_v, self.xy())
            self.states.append(ctrl.state)
            self.cmds.append((v_cmd, w_cmd))
            if ctrl.done or ctrl.state == 'idle':
                return t
            if self.clear_block_on_retreat and ctrl.state == 'retry':
                self.forward_block_s = None
            raw_ds = v_cmd * self.speed_scale * dt
            new_s = self.s + raw_ds
            if raw_ds > 0.0 and self.forward_block_s is not None and new_s > self.forward_block_s:
                new_s = max(self.s, self.forward_block_s)
            if raw_ds < 0.0 and self.backward_block_s is not None and new_s < self.backward_block_s:
                new_s = min(self.s, self.backward_block_s)
            self.odom_v = (new_s - self.s) / dt
            self.s = new_s
        return t


def test_normal_dock_stops_on_front_distance():
    """정면 라이다 거리가 stop_dist 미만으로 연속 stop_confirm 번 들어오면 정지하고 docked 가 된다."""
    ctrl = DockController()
    assert ctrl.state == 'idle'
    assert not ctrl.done

    sim = SimWorld(wall_s=0.45, yaw=math.radians(35.0), origin=(1.2, -0.8))
    ctrl.start_dock(10.0)
    assert ctrl.state == 'approach'
    sim.run(ctrl, t0=10.0)

    assert ctrl.state == 'docked'
    assert ctrl.done
    assert ctrl.reason is None
    assert ctrl.retries == 0
    assert sim.front() is not None and sim.front() < ctrl.cfg.stop_dist
    assert sim.cmds[-1] == (0.0, 0.0)
    # V자 입구 기구 정렬을 믿으므로 회전 명령은 항상 0 이어야 한다
    assert all(w == 0.0 for _, w in sim.cmds)
    # 종료 상태에서 다시 step 을 불러도 (0.0, 0.0) 이고 상태가 유지된다
    assert ctrl.step(50.0, 0.5, 0.0, sim.xy()) == (0.0, 0.0)
    assert ctrl.state == 'docked'


def test_stop_confirm_requires_consecutive_frames():
    """front < stop_dist 가 1번만 나오고 0.30 이나 None 이 오면 계속 전진하고, 연속 2번이면 docked 된다."""
    ctrl = DockController()
    ctrl.start_dock(0.0)
    assert ctrl.step(0.0, 0.40, 0.04, (0.0, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    # 0.20m 전진 후 0.17 한 번 → 연속 1회라 아직 전진
    assert ctrl.step(5.0, 0.17, 0.04, (0.20, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.state == 'approach'
    # 바로 0.30 이 오면 카운트 0 초기화 → 계속 전진
    assert ctrl.step(5.2, 0.30, 0.04, (0.208, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.state == 'approach'
    # 0.17 뒤 None 이 끼어도 카운트 0 초기화 → 다음 0.17 한 번만으로는 아직 전진
    assert ctrl.step(5.4, 0.17, 0.04, (0.216, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(5.6, None, 0.04, (0.224, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(5.8, 0.17, 0.04, (0.232, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.state == 'approach'
    # 연속 2번째 0.17 → 정지 확정 및 docked
    assert ctrl.step(6.0, 0.17, 0.04, (0.240, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'docked'
    assert ctrl.done
    assert ctrl.reason is None


def test_wall_contact_stall_within_margin_counts_as_docked():
    """정지 거리(0.18m) 직전에 벽에 닿아 끼였더라도 stop_dist + stall_ok_margin(0.23m) 안이면 docked 로 인정한다."""
    ctrl = DockController()
    # wall_s=0.45, forward_block_s=0.25 → 막힌 지점의 정면 거리 = 0.20m (0.18 이상, 0.23 이하, 전진 0.25m >= 0.15m)
    sim = SimWorld(wall_s=0.45, forward_block_s=0.25)
    ctrl.start_dock(0.0)
    sim.run(ctrl)

    assert ctrl.state == 'docked'
    assert ctrl.done
    assert ctrl.reason is None
    assert ctrl.retries == 0
    assert 'retreat' not in sim.states


def test_wall_contact_stall_exact_margin_boundary():
    """min_forward 이상 전진한 뒤 정확히 stop_dist + stall_ok_margin(0.23m) 경계에서 끼여도 docked 로 인정한다."""
    ctrl = DockController()
    ctrl.start_dock(0.0)
    assert ctrl.step(0.0, 0.43, 0.04, (1.8, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(5.0, 0.23, 0.0, (2.0, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(7.0, 0.23, 0.0, (2.0, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'docked'
    assert ctrl.reason is None


def test_lidar_min_range_blind_zone_uses_last_front_on_stall():
    """0.20 → 0.19 뒤 라이다 최소 측정 거리 안쪽이라 None 이 되고 벽에 끼이면 _last_front 로 docked 인정한다."""
    ctrl = DockController()
    ctrl.start_dock(0.0)
    assert ctrl.step(0.0, 0.45, 0.04, (0.0, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(6.0, 0.20, 0.04, (0.25, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(6.2, 0.19, 0.04, (0.26, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    # 최소 측정 거리 안쪽 진입 → front 가 None, 벽 접촉으로 속도 0 이 stall_sec 지속
    assert ctrl.step(6.4, None, 0.0, (0.27, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(7.4, None, 0.0, (0.27, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.step(8.4, None, 0.0, (0.27, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'docked'
    assert ctrl.done
    assert ctrl.reason is None
    assert ctrl.retries == 0

    # 시뮬 헬퍼에서도 stop_dist(0.18) 도달 직전 lidar_min_range(0.185) 안쪽으로 사라진 뒤 벽에 막히면 docked
    ctrl_sim = DockController()
    sim_blind = SimWorld(wall_s=0.45, lidar_min_range=0.185, forward_block_s=0.28)
    ctrl_sim.start_dock(0.0)
    sim_blind.run(ctrl_sim)
    assert ctrl_sim.state == 'docked'
    assert ctrl_sim.reason is None
    assert ctrl_sim.retries == 0

    # 반대로 처음부터 끝까지 front 가 None 이면 _last_front 도 None 이라 retreat → retry → failed(stuck)
    ctrl_none = DockController()
    sim_none = SimWorld(wall_s=None, forward_block_s=0.25, clear_block_on_retreat=False)
    ctrl_none.start_dock(0.0)
    sim_none.run(ctrl_none)
    assert 'retreat' in sim_none.states
    assert 'retry' in sim_none.states
    assert ctrl_none.state == 'failed'
    assert ctrl_none.reason == 'stuck'
    assert ctrl_none.retries == 1


def test_min_forward_blocks_fake_dock_at_start_or_short_advance():
    """시작 위치 대비 전진 거리가 min_forward 미만일 때 정지·벽 접촉 끼임이 나면 failed(blocked) 처리한다."""
    # 1) 출발 위치에서 바로 정면에 장애물(front=0.15) → failed(blocked)
    ctrl_start = DockController()
    ctrl_start.start_dock(0.0)
    assert ctrl_start.step(0.0, 0.15, 0.0, (0.0, 0.0)) == (ctrl_start.cfg.approach_speed, 0.0)
    assert ctrl_start.step(0.2, 0.15, 0.04, (0.008, 0.0)) == (0.0, 0.0)
    assert ctrl_start.state == 'failed'
    assert ctrl_start.done
    assert ctrl_start.reason == 'blocked'

    # 2) 0.1m 전진(< min_forward 0.15m) 뒤 정면 거리 정지 → failed(blocked)
    ctrl_short = DockController()
    ctrl_short.start_dock(0.0)
    assert ctrl_short.step(0.0, 0.28, 0.04, (0.0, 0.0)) == (ctrl_short.cfg.approach_speed, 0.0)
    assert ctrl_short.step(2.5, 0.17, 0.04, (0.10, 0.0)) == (ctrl_short.cfg.approach_speed, 0.0)
    assert ctrl_short.step(2.7, 0.16, 0.04, (0.108, 0.0)) == (0.0, 0.0)
    assert ctrl_short.state == 'failed'
    assert ctrl_short.reason == 'blocked'

    # 3) 0.1m 전진 뒤 벽 접촉 끼임(front=0.20) → 역시 failed(blocked)
    ctrl_stall = DockController()
    sim_stall = SimWorld(wall_s=0.30, forward_block_s=0.10)
    ctrl_stall.start_dock(0.0)
    sim_stall.run(ctrl_stall)
    assert ctrl_stall.state == 'failed'
    assert ctrl_stall.reason == 'blocked'

    # 4) 재시도 경로: 0.20m 전진·끼임(front=0.30) → 0.15m 후진(s=0.05) → 재시도로 독 도달(s≈0.328 >= 0.15) → docked
    ctrl_retry = DockController()
    sim_retry = SimWorld(wall_s=0.50, forward_block_s=0.20, clear_block_on_retreat=True)
    ctrl_retry.start_dock(0.0)
    sim_retry.run(ctrl_retry)
    assert 'retreat' in sim_retry.states
    assert 'retry' in sim_retry.states
    assert ctrl_retry.state == 'docked'
    assert ctrl_retry.reason is None
    assert ctrl_retry.retries == 1


def test_outside_stall_retreats_and_retries_to_docked():
    """독 밖에서 끼이면 retreat_dist 만큼 후진한 뒤 딱 한 번 retry 전진해 정상 docked 된다."""
    ctrl = DockController()
    # s=0.10 에서 걸림 → 정면 거리 0.35m (> 0.23m) → 후진 복구 후 막힘 해제 → s≈0.276m 도달
    sim = SimWorld(wall_s=0.45, forward_block_s=0.10, clear_block_on_retreat=True)
    ctrl.start_dock(0.0)
    sim.run(ctrl)

    assert 'retreat' in sim.states
    assert 'retry' in sim.states
    assert ctrl.state == 'docked'
    assert ctrl.done
    assert ctrl.reason is None
    assert ctrl.retries == 1


def test_retry_stall_fails_with_stuck():
    """후진 뒤 재시도(retry) 전진에서도 다시 끼이면 더 이상 재시도하지 않고 failed(stuck) 된다."""
    ctrl = DockController()
    sim = SimWorld(wall_s=0.45, forward_block_s=0.10, clear_block_on_retreat=False)
    ctrl.start_dock(0.0)
    sim.run(ctrl)

    assert 'retreat' in sim.states
    assert 'retry' in sim.states
    assert ctrl.state == 'failed'
    assert ctrl.done
    assert ctrl.reason == 'stuck'
    assert ctrl.retries == 1
    assert sim.cmds[-1] == (0.0, 0.0)


def test_retreat_timeout_fails():
    """끼임 뒤 복구 후진이 retreat_timeout 안에 retreat_dist 에 도달하지 못하면 failed(retreat_timeout) 된다."""
    ctrl = DockController()
    # s=0.10 에서 전진 끼임 → 후진 시작 후 s=0.05 에서 뒤도 막힘(0.05m 만 이동 < 0.15m)
    sim = SimWorld(wall_s=0.45, forward_block_s=0.10, backward_block_s=0.05)
    ctrl.start_dock(0.0)
    sim.run(ctrl)

    assert ctrl.state == 'failed'
    assert ctrl.done
    assert ctrl.reason == 'retreat_timeout'
    assert sim.cmds[-1] == (0.0, 0.0)


def test_dock_timeout_fails():
    """전체 진입 시간이 dock_timeout 을 넘기면 failed(timeout) 된다."""
    ctrl = DockController()
    # 속도 배율 0.35 → 실제 속도 0.014m/s (>= stall_lin 0.01 이라 끼임 아님), 25초 동안 0.35m 이동(<= max_forward 0.6)
    sim = SimWorld(wall_s=1.0, speed_scale=0.35)
    ctrl.start_dock(5.0)
    end_t = sim.run(ctrl, t0=5.0)

    assert ctrl.state == 'failed'
    assert ctrl.done
    assert ctrl.reason == 'timeout'
    assert end_t == pytest.approx(5.0 + ctrl.cfg.dock_timeout)


def test_overshoot_fails_when_no_dock_wall_reached():
    """정면 벽이 먼 상태에서 전진 거리가 max_forward 를 넘으면 failed(overshoot) 된다."""
    ctrl = DockController()
    sim = SimWorld(wall_s=2.0)
    ctrl.start_dock(0.0)
    sim.run(ctrl)

    assert ctrl.state == 'failed'
    assert ctrl.done
    assert ctrl.reason == 'overshoot'
    assert sim.s > ctrl.cfg.max_forward


def test_front_none_still_applies_stall_timeout_and_overshoot():
    """라이다 정면 값이 None 이어도 정지 판정만 못 할 뿐 끼임·timeout·overshoot 규칙은 모두 동작한다."""
    # 1) front=None 상태에서 장애물에 막힘 → 벽 접촉 docked 로 오판하지 않고 후진·재시도 후 stuck
    ctrl_stuck = DockController()
    sim_stuck = SimWorld(wall_s=None, forward_block_s=0.25, clear_block_on_retreat=False)
    ctrl_stuck.start_dock(0.0)
    sim_stuck.run(ctrl_stuck)
    assert ctrl_stuck.state == 'failed'
    assert ctrl_stuck.reason == 'stuck'
    assert ctrl_stuck.retries == 1

    # 2) front=None 상태에서 저속 주행으로 전체 시간 초과 → timeout
    ctrl_to = DockController()
    sim_to = SimWorld(wall_s=None, speed_scale=0.35)
    ctrl_to.start_dock(0.0)
    sim_to.run(ctrl_to)
    assert ctrl_to.state == 'failed'
    assert ctrl_to.reason == 'timeout'

    # 3) front=None 상태에서 허공 전진 → max_forward 초과 시 overshoot
    ctrl_ov = DockController()
    sim_ov = SimWorld(wall_s=None)
    ctrl_ov.start_dock(0.0)
    sim_ov.run(ctrl_ov)
    assert ctrl_ov.state == 'failed'
    assert ctrl_ov.reason == 'overshoot'


def test_undock_succeeds():
    """이탈 시 retreat_speed 로 undock_dist 만큼 후진하면 undocked 상태가 된다."""
    ctrl = DockController()
    sim = SimWorld(s0=0.30, wall_s=0.45)
    ctrl.start_undock(0.0)
    assert ctrl.state == 'undocking'
    sim.run(ctrl)

    assert ctrl.state == 'undocked'
    assert ctrl.done
    assert ctrl.reason is None
    assert sim.s == pytest.approx(0.0, abs=0.01)
    assert sim.cmds[0] == (-ctrl.cfg.retreat_speed, 0.0)
    assert sim.cmds[-1] == (0.0, 0.0)


def test_undock_stall_and_timeout_fail_without_retry():
    """이탈 중 끼이면 재시도 없이 failed(stuck), 느려서 시간 초과되면 failed(timeout) 된다."""
    ctrl_stuck = DockController()
    sim_stuck = SimWorld(s0=0.30, backward_block_s=0.20)
    ctrl_stuck.start_undock(0.0)
    sim_stuck.run(ctrl_stuck)
    assert ctrl_stuck.state == 'failed'
    assert ctrl_stuck.done
    assert ctrl_stuck.reason == 'stuck'
    assert ctrl_stuck.retries == 0

    ctrl_to = DockController()
    # 실제 후진 속도 -0.015m/s (|v| >= 0.01 이라 끼임 아님), 10초 동안 0.15m 만 이동 (< undock_dist 0.30m)
    sim_to = SimWorld(s0=0.30, speed_scale=0.30)
    ctrl_to.start_undock(0.0)
    sim_to.run(ctrl_to)
    assert ctrl_to.state == 'failed'
    assert ctrl_to.done
    assert ctrl_to.reason == 'timeout'


def test_custom_config_respected():
    """사용자 지정 DockConfig 값(속도·정지 거리·연속 확인 수·최소 전진 거리·이탈 거리)이 그대로 반영된다."""
    cfg = DockConfig(
        approach_speed=0.03,
        stop_dist=0.22,
        stop_confirm=3,
        min_forward=0.12,
        retreat_speed=0.06,
        undock_dist=0.18,
    )
    ctrl = DockController(cfg)
    ctrl.start_dock(0.0)
    assert ctrl.step(0.0, 0.38, 0.0, (0.0, 0.0)) == (0.03, 0.0)
    assert ctrl.step(4.5, 0.21, 0.03, (0.135, 0.0)) == (0.03, 0.0)
    assert ctrl.step(4.7, 0.21, 0.03, (0.141, 0.0)) == (0.03, 0.0)
    assert ctrl.step(4.9, 0.21, 0.03, (0.147, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'docked'

    ctrl.start_undock(6.0)
    assert ctrl.step(6.0, 0.21, 0.0, (0.147, 0.0)) == (-0.06, 0.0)
    assert ctrl.step(9.0, 0.39, -0.06, (-0.033, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'undocked'


def test_cancel_stops_and_resets_to_idle():
    """진입·이탈 도중 cancel() 을 호출하면 idle 로 돌아가고 명령은 (0.0, 0.0) 이 된다."""
    ctrl = DockController()
    ctrl.start_dock(0.0)
    assert ctrl.step(0.0, 0.4, 0.04, (0.0, 0.0)) == (ctrl.cfg.approach_speed, 0.0)
    assert ctrl.state == 'approach'

    ctrl.cancel()
    assert ctrl.state == 'idle'
    assert not ctrl.done
    assert ctrl.reason is None
    assert ctrl.step(0.5, 0.1, 0.0, (0.0, 0.0)) == (0.0, 0.0)
    assert ctrl.state == 'idle'

    # 취소 후 이탈이나 재진입을 새로 시작할 수 있어야 한다
    ctrl.start_undock(1.0)
    assert ctrl.step(1.0, 0.15, -0.05, (0.3, 0.0)) == (-ctrl.cfg.retreat_speed, 0.0)
    ctrl.cancel()
    assert ctrl.state == 'idle'
    assert ctrl.step(1.5, 0.15, 0.0, (0.3, 0.0)) == (0.0, 0.0)


def test_front_min_wraparound_minus_pi_and_zero_scans():
    """angle_min=-pi 스캔과 angle_min=0 스캔 모두에서 0° 근처 정면 섹터만 정확히 읽는다."""
    inc = 2.0 * math.pi / 360.0

    # 1) angle_min = -pi 스캔: index 180 이 0°, index 0 은 -180°(뒤쪽)
    ranges_mpi = [1.0] * 360
    ranges_mpi[0] = 0.05      # 뒤쪽(-180°) 가까운 값은 무시되어야 함
    ranges_mpi[175] = 0.32    # -5° (정면 섹터 안)
    ranges_mpi[184] = 0.24    # +4° (정면 섹터 안)
    assert front_min(ranges_mpi, -math.pi, inc, 20.0) == pytest.approx(0.24)

    # 2) angle_min = 0 스캔: index 0..10 (0°..+10°) 과 index 350..359 (-10°..-1°) 가 정면 섹터
    ranges_zero = [1.0] * 360
    ranges_zero[180] = 0.05   # 뒤쪽(180°) 무시
    ranges_zero[355] = 0.21   # 355° = -5° (랩어라운드 정면 섹터 안)
    ranges_zero[4] = 0.28     # +4°
    assert front_min(ranges_zero, 0.0, inc, 20.0) == pytest.approx(0.21)


def test_front_min_sector_boundary_and_invalid_values():
    """섹터 경계(±sector_deg/2) 포함·바깥 제외 및 inf·nan·0 이하 제외를 검증한다."""
    inc = 2.0 * math.pi / 360.0

    # angle_min = -pi 에서 sector_deg=20° → 경계는 index 170(-10°), index 190(+10°)
    ranges = [1.0] * 360
    ranges[169] = 0.10        # -11° (섹터 밖 → 제외)
    ranges[191] = 0.11        # +11° (섹터 밖 → 제외)
    ranges[170] = 0.34        # -10° (정확히 경계 → 포함)
    ranges[190] = 0.29        # +10° (정확히 경계 → 포함)
    assert front_min(ranges, -math.pi, inc, 20.0) == pytest.approx(0.29)

    # 정면 섹터 안에 inf, -inf, nan, 0, 음수가 섞여 있어도 모두 제외하고 유효 양수 최소값만 반환
    noisy = [float('inf')] * 360
    noisy[178] = 0.0
    noisy[179] = -0.15
    noisy[180] = float('nan')
    noisy[181] = float('inf')
    noisy[182] = float('-inf')
    noisy[183] = 0.37
    assert front_min(noisy, -math.pi, inc, 20.0) == pytest.approx(0.37)

    # 정면 섹터에 유효값이 하나도 없으면 뒤쪽에 유효값이 있어도 None 반환
    no_front = [float('inf')] * 360
    no_front[180] = 0.0
    no_front[181] = float('nan')
    no_front[0] = 0.20        # 뒤쪽(-180°) 유효값은 정면이 아님
    assert front_min(no_front, -math.pi, inc, 20.0) is None
    assert front_min([], -math.pi, inc, 20.0) is None


def test_sector_min_left_right():
    """sector_min: 0° 정면, + 왼쪽. 0~2π 스캔(시뮬)에서 오른쪽(-) 섹터도 찾는다."""
    from tb3_core.dock import sector_min
    n = 360
    inc = 2 * math.pi / n
    ranges = [3.0] * n
    ranges[60] = 0.30                       # 왼쪽 60°
    ranges[300] = 0.25                      # 오른쪽 60° (= 300°)
    ranges[301] = float('inf')
    assert sector_min(ranges, 0.0, inc, 45.0, 100.0) == 0.30
    assert sector_min(ranges, 0.0, inc, -100.0, -45.0) == 0.25
    assert sector_min([float('nan')] * n, 0.0, inc, 45.0, 100.0) is None


def test_steer_helpers():
    """조향 순수 함수: 왼쪽에 치우치면 오른쪽(-)으로 돈다, 상한, yaw 맞춤 최소 속도."""
    from tb3_core.dock import align_w, lateral_offset, sector_min, steer_w
    # 독 방향 -y(-π/2): 진행 방향 기준 왼쪽은 +x
    assert lateral_offset(-0.30, -0.6, -0.40, -0.45, -math.pi / 2) > 0
    assert abs(lateral_offset(-0.40, -0.9, -0.40, -0.45, -math.pi / 2)) < 1e-9
    assert steer_w(0.05, 0.0, 3.0, 0.4, 1.5, 0.3) < 0          # 왼쪽 치우침 → 오른쪽으로
    assert steer_w(-0.05, 0.0, 3.0, 0.4, 1.5, 0.3) > 0
    assert steer_w(0.0, 0.1, 3.0, 0.4, 1.5, 0.3) > 0           # 방향만 틀어짐 → 되돌림
    assert abs(steer_w(5.0, 0.0, 3.0, 0.4, 1.5, 0.3)) <= 0.3 + 1e-9
    assert align_w(0.02, 1.5, 0.4, 0.15) == 0.15                # 작은 오차도 최소 속도
    assert align_w(-2.0, 1.5, 0.4, 0.15) == -0.4
    assert align_w(0.0, 1.5, 0.4, 0.15) == 0.0
    # 최소 측정 거리 미만은 버림
    n = 360
    r = [3.0] * n
    r[60] = 0.05
    r[61] = 0.30
    assert sector_min(r, 0.0, 2 * math.pi / n, 45.0, 100.0, min_range=0.12) == 0.30


def test_front_wall_angle_and_marker_lateral_offset():
    """평평한 정면 벽 라이다 각도 추정과 회전 불변 마커 옆 오차 계산을 검증한다."""
    from tb3_core.dock import front_wall_angle, marker_lateral_offset

    n = 360
    inc = 2.0 * math.pi / n

    def wall_scan(dist_perp: float, robot_turn_ccw: float) -> list[float]:
        # 벽 수직 방향에서 로봇이 왼쪽(CCW)으로 robot_turn_ccw 만큼 돌아간 상태의 스캔:
        # 광선 방향 a(로봇 기준)는 벽 법선 기준 (a + robot_turn_ccw) → r = dist_perp / cos(a + robot_turn_ccw)
        out = [3.0] * n
        for i in range(n):
            a = i * inc
            a_w = math.atan2(math.sin(a), math.cos(a))
            if abs(a_w) <= math.radians(40.0):
                c = math.cos(a_w + robot_turn_ccw)
                if c > 0.2:
                    out[i] = dist_perp / c
        return out

    # 1) 정면 수직 → 0 rad
    assert front_wall_angle(wall_scan(0.45, 0.0), 0.0, inc) == pytest.approx(0.0, abs=1e-4)
    # 2) 로봇이 왼쪽(+15°)으로 돌아감 → 오른쪽(-15°)으로 돌려야 벽에 수직
    assert front_wall_angle(wall_scan(0.45, math.radians(15.0)), 0.0, inc) == pytest.approx(
        -math.radians(15.0), abs=1e-3
    )
    # 3) 로봇이 오른쪽(-20°)으로 돌아감 → 왼쪽(+20°)으로 돌려야 벽에 수직
    assert front_wall_angle(wall_scan(0.45, math.radians(-20.0)), 0.0, inc) == pytest.approx(
        math.radians(20.0), abs=1e-3
    )

    # 4) 평평한 벽이 아닌 V자/계단 장애물은 RMS 잔차 초과로 None 반환
    jagged = wall_scan(0.45, 0.0)
    for k in range(0, 15, 2):
        jagged[k] += 0.12
    assert front_wall_angle(jagged, 0.0, inc) is None

    # 5) marker_lateral_offset: 중심선 위에 서서 고개만 +25° 돌린 경우 lat == 0 이어야 함
    d = 0.50
    turn_ccw = math.radians(25.0)
    heading_err = -turn_ccw
    # 중심선 위 로봇에서 본 마커 좌표: bx = d cos(25°), by = -d sin(25°) (오른쪽에 보임)
    bx = d * math.cos(turn_ccw)
    by = -d * math.sin(turn_ccw)
    assert marker_lateral_offset(bx, by, heading_err) == pytest.approx(0.0, abs=1e-9)

    # 실제로 중심선보다 왼쪽으로 +0.12m 치우친 채 +20° 돌아간 경우 → 정확히 +0.12m 복원
    true_lat = 0.12
    turn2 = math.radians(20.0)
    # 월드 좌표: 마커 (0, 0), 벽 법선 -y. 로봇 위치 (-true_lat, -d), 로봇 yaw = 90° + turn2
    rx, ry, ryaw = -true_lat, -d, math.pi / 2.0 + turn2
    # 로봇 좌표계로 본 마커 벡터: R(-ryaw) * (0 - rx, 0 - ry)
    dx_w, dy_w = -rx, -ry
    bx2 = dx_w * math.cos(ryaw) + dy_w * math.sin(ryaw)
    by2 = -dx_w * math.sin(ryaw) + dy_w * math.cos(ryaw)
    assert marker_lateral_offset(bx2, by2, -turn2) == pytest.approx(true_lat, abs=1e-9)

def test_wall_heading_hold_uses_odom_and_stops_on_overshoot():
    """정차 중 방향 유지: 라이다 오차가 두 번 연달아 넘으면 시작, 회전은 오도메트리 yaw 로 닫고
    목표를 지나치면 바로 멈춘다(라이다로 닫으면 늦어서 ±0.06 을 왕복하던 문제, 12/15)."""
    from tb3_core.dock import WallHeadingHold

    h = WallHeadingHold(start_tol=0.06, stop_tol=0.02, confirm_n=2, settle_sec=1.0, max_sec=5.0)
    yaw = -1.50                                       # 벽 수직은 -1.571 → 라이다 오차 -0.071
    assert h.update(0.0, 0.05, yaw) == (False, None, None)      # 허용치 안
    assert h.update(0.2, -0.071, yaw) == (False, None, None)    # 한 번은 잡음일 수 있음
    turn, e, ev = h.update(0.4, -0.071, yaw)
    assert (turn, ev) == (True, 'start') and e == pytest.approx(-0.071)
    assert h.target == pytest.approx(-1.571)
    # 회전 중에는 라이다 값(늦은 값)을 보지 않고 오도메트리로 남은 오차를 계산
    turn, e, ev = h.update(0.6, +0.3, -1.53)
    assert turn and ev is None and e == pytest.approx(-0.041)
    # 목표를 지나침(-1.60) → 반대로 돌지 않고 멈춤
    assert h.update(0.8, -0.071, -1.60) == (False, None, 'stop')
    # 멈춘 뒤 settle_sec 동안은 라이다 오차가 커도 시작 안 함
    assert h.update(1.2, 0.08, -1.60) == (False, None, None)
    assert h.update(1.6, 0.08, -1.60) == (False, None, None)
    # settle 뒤 다시 두 번 연달아 넘으면 시작
    assert h.update(2.0, 0.08, -1.60)[0] is False
    assert h.update(2.2, 0.08, -1.60)[2] == 'start'
    # 오래 못 맞추면 max_sec 에서 멈춤
    assert h.update(7.3, None, -1.60) == (False, None, 'stop')


def test_hold_sector_reduces_wall_angle_noise():
    """정차 거리(라이다~벽 0.16m)에서 라이다 잡음 1cm 일 때 80° 섹터가 30° 섹터보다 각도 추정이 훨씬 안정적이다
    (12/15 시뮬: 30° 에서 ±0.1rad 흔들려 보정이 진동)."""
    import random
    from tb3_core.dock import front_wall_angle

    n = 360
    inc = 2.0 * math.pi / n
    rng = random.Random(0)

    def noisy_scan():
        out = [3.0] * n
        for i in range(n):
            a = math.atan2(math.sin(i * inc), math.cos(i * inc))
            if abs(a) <= math.radians(50.0):
                out[i] = 0.16 / math.cos(a) + rng.gauss(0.0, 0.01)
        return out

    def spread(sector):
        errs = []
        for _ in range(200):
            e = front_wall_angle(noisy_scan(), 0.0, inc, sector_deg=sector, min_range=0.12)
            if e is not None:
                errs.append(e)
        m = sum(errs) / len(errs)
        return math.sqrt(sum((e - m) ** 2 for e in errs) / len(errs)), len(errs)

    sd30, n30 = spread(30.0)
    sd80, n80 = spread(80.0)
    assert n80 >= 190
    assert sd80 < 0.02                    # 80°: start_tol 0.06 의 1/3 미만 → 잡음으로 보정이 켜지지 않음
    assert sd80 < sd30 / 2

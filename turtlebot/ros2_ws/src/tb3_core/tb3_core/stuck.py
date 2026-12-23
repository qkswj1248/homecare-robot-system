"""끼임 감지 (ROS 무관): 이동 명령은 나가는데 로봇이 실제로 움직이지 않음.

12/12 Gazebo 에서 NAV2 가 회전 명령(0.5~0.7rad/s)을 계속 보내는데 바퀴 속도가 0인 채로 90초씩
순찰 실패를 반복하고, heartbeat 는 mode=patrol 로 정상인 척한 일이 있었다.

- StallMonitor: /cmd_vel(명령)과 오도메트리(실제)를 비교. 명령이 있는데 stall_sec 동안 실제 움직임이 없으면 끼임.
  시뮬 diff_drive 오도메트리는 실제 위치 기준이라 막히면 0 이 된다. 실물은 바퀴 엔코더 기준이라
  모터가 멈추는 경우는 잡지만, 바퀴가 헛도는 경우는 못 잡는다 → robot_node 가 순찰 연속 실패 횟수로 한 번 더 거른다.
- rear_clear: 라이다로 뒤쪽이 비었는지 (복구 후진 전에 확인).
"""
import math


class StallMonitor:
    def __init__(self, stall_sec=3.0, cmd_lin=0.03, cmd_ang=0.15, act_lin=0.01, act_ang=0.03, cmd_fresh=0.5):
        self.stall_sec = stall_sec
        self.cmd_lin, self.cmd_ang = cmd_lin, cmd_ang     # 이보다 큰 명령만 '움직이라는 명령'
        self.act_lin, self.act_ang = act_lin, act_ang     # 실제 속도가 이보다 작으면 '안 움직임'
        self.cmd_fresh = cmd_fresh                        # 명령이 이보다 오래됐으면 명령 없음으로 봄
        self._cmd = (0.0, 0.0)
        self._cmd_t = None
        self._since = None

    def on_cmd(self, v, w, now):
        self._cmd = (v, w)
        self._cmd_t = now

    def reset(self):
        self._since = None

    def update(self, odom_v, odom_w, now):
        """→ True 면 끼임 (stall_sec 이상 이어짐). 한 번 True 를 낸 뒤에는 reset() 전까지 다시 세지 않는다."""
        commanded = (self._cmd_t is not None and now - self._cmd_t <= self.cmd_fresh and
                     (abs(self._cmd[0]) > self.cmd_lin or abs(self._cmd[1]) > self.cmd_ang))
        still = abs(odom_v) < self.act_lin and abs(odom_w) < self.act_ang
        if not (commanded and still):
            if self._since != -1.0:
                self._since = None
            return False
        if self._since is None:
            self._since = now
        if self._since == -1.0:
            return False
        if now - self._since >= self.stall_sec:
            self._since = -1.0                            # 보고함 → reset() 까지 조용히
            return True
        return False


def rear_min(ranges, angle_min, angle_increment, sector_deg=60.0):
    """라이다 스캔에서 뒤쪽(180° ± sector/2) 최소 거리. 유효값이 없으면 None."""
    half = math.radians(sector_deg) / 2.0
    vals = []
    for i, r in enumerate(ranges):
        a = angle_min + i * angle_increment
        d = abs(math.atan2(math.sin(a - math.pi), math.cos(a - math.pi)))
        if d <= half and math.isfinite(r) and r > 0.0:
            vals.append(r)
    return min(vals) if vals else None


def rear_clear(ranges, angle_min, angle_increment, sector_deg=60.0, min_dist=0.35):
    """뒤쪽 최소 거리가 min_dist 보다 크면 True. 유효값이 없으면 False(모름 = 위험)."""
    m = rear_min(ranges, angle_min, angle_increment, sector_deg)
    return m is not None and m > min_dist

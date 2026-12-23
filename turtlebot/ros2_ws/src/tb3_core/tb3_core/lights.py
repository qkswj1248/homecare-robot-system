"""조명·촬영 LED 판단 (ROS 무관, 12/13 설계 결정 3번·4번).

- 조명(illumination): 경로 A(좌표를 받고 출동) + 야간일 때만 켠다. 야간 = 설정한 시간대이거나 영상이 어두움.
  순찰(경로 B)에서는 켜지 않는다 (자는 사람을 깨우지 않게). 응급이 끝나면 끈다.
- 촬영 LED(rec): 영상을 관제로 송출하는 동안 켠다(interface H절, 12/14: 송출은 바닥 발견·경로 A 도착부터).
  "지금 찍어 보내고 있다"를 집 안 사람에게 알림. sending 을 안 주면 예전처럼 응급 동안 켠다.
실물: Pi4 GPIO 의 LED 모듈(MOSFET 구동)이 /tb3/light·/tb3/rec_led (std_msgs/Bool) 를 구독해 켜고 끈다 (구매 전).
"""


def is_night(hour, start_hour=22, end_hour=6):
    """hour(0~23)가 야간 시간대인지. start > end 면 자정을 넘는 구간 (22시~6시)."""
    if start_hour == end_hour:
        return False
    if start_hour < end_hour:
        return start_hour <= hour < end_hour
    return hour >= start_hour or hour < end_hour


def dispatch_clip_for(source, allowed_sources=('simulation', 'activity_alarm'), clip='dispatch_notice', *, resumed=False):
    """응급 시작 시 발행할 출동 음성 고지 클립 키 (interface H절).

    경로 A(simulation)·활동 미감지(activity_alarm) 등 설정된 출동 source 일 때만 클립 키를 돌려주고,
    순찰 중 발견(robot_camera)이나 재시작 복구(resumed=True)에서는 None 을 돌려준다.
    """
    c = (clip or '').strip()
    if resumed or not c or source not in (allowed_sources or ()):
        return None
    return c


class Lights:
    """원하는 상태를 계산하고, 바뀐 것만 돌려준다 (노드가 토픽으로 낸다)."""

    def __init__(self, night_light=True):
        self.night_light = night_light
        self.light = False
        self.rec = False

    def update(self, *, emergency, source, night, dark, sending=None):
        """emergency: 응급 중, source: 'simulation'(경로 A)·'robot_camera'(경로 B)·None,
        night: 야간 시간대, dark: 지금 영상이 어두움.
        반환: [('light'|'rec', bool)] 바뀐 것만. 한 번 켠 조명은 응급이 끝날 때까지 유지 (켜면 밝아져 dark 가 풀리므로)."""
        light = self.light
        if not emergency:
            light = False
        elif self.night_light and source == 'simulation' and (night or dark):
            light = True
        rec = bool(emergency) if sending is None else bool(emergency and sending)
        out = []
        if light != self.light:
            self.light = light
            out.append(('light', light))
        if rec != self.rec:
            self.rec = rec
            out.append(('rec', rec))
        return out

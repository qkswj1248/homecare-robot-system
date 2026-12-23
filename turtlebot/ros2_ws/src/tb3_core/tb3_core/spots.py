"""자리 기억: 한동안 다시 보지 않을 자리(무시 목록)와 같은 자리에서 반복된 dismiss. ROS 무관.

    mem = SpotMemory(radius=0.6)
    mem.ignore(pos, sec, now, kind='dismiss' | 'ended')
    mem.is_ignored(pos, now, lying_sure=False)
    mem.saw_upright(pos, now)                     # 그 자리에서 사람이 앉거나 서 있는 것을 봄 → 다시 무장
    n = mem.note_dismiss(pos, now)                # 판단 못 하고 지나간(dismiss) 횟수 (이번 포함)

설계 결정 13번 (12/13, step/design_decisions.md)
  같은 자리에서 '확인 못 함 → 지나감'이 repeat_window_sec 안에 repeat_n 번 쌓이면 판단 정책 대신 관제에 넘긴다
  (suspected, repeated_unconfirmed). 로봇이 끝내 판단 못 하는 것(인식 어려운 자세의 사람이든 옷 더미든)은
  사람에게 한 번 묻고 끝낸다. 관제가 end_emergency 로 닫은 자리는 길게(ignore_after_end_sec) 무시한다.
다시 무장 (13번·14번 같은 원칙): 무시 중인 자리라도 그 자리에서 사람이 앉거나 서 있는 것을 본 뒤(=회복·자리 비움)
  다시 확정 누움이 보이면 새 낙상으로 본다. 그대로 누워 있는 마네킹·물건은 계속 무시한다.
"""
import math

# 판단을 못 하고 지나간 dismiss (반복되면 관제로). 서 있음·회복·누워도 되는 구역은 '괜찮음'이 확인된 것이라 안 셈
UNCERTAIN_DISMISS = ('person_lost', 'observe_timeout', 'not_lying_after_repositions')


class SpotMemory:
    def __init__(self, radius=0.6, repeat_n=3, repeat_window_sec=600.0):
        self.radius = radius
        self.repeat_n = repeat_n
        self.repeat_window_sec = repeat_window_sec
        self.ignored = []          # [{'x', 'y', 'until', 'kind', 'armed'}]
        self.dismissed = []        # [(x, y, t)]

    def _near(self, pos, x, y):
        return pos is not None and math.hypot(pos[0] - x, pos[1] - y) <= self.radius

    def ignore(self, pos, sec, now, kind='dismiss'):
        if pos is not None:
            self.ignored.append({'x': pos[0], 'y': pos[1], 'until': now + sec, 'kind': kind, 'armed': False})

    def is_ignored(self, pos, now, lying_sure=False):
        """pos 근처에 무시 중인 자리가 있나. lying_sure(확정 누움)이고 그 자리가 다시 무장됐으면 무시하지 않고 지운다."""
        self.ignored = [e for e in self.ignored if e['until'] > now]
        hit = [e for e in self.ignored if self._near(pos, e['x'], e['y'])]
        if not hit:
            return False
        if lying_sure and any(e['armed'] for e in hit):
            self.ignored = [e for e in self.ignored if e not in hit]
            return False
        return True

    def saw_upright(self, pos, now):
        """그 자리에서 사람이 앉거나 서 있음 → 이후 확정 누움은 새 낙상."""
        for e in self.ignored:
            if e['until'] > now and self._near(pos, e['x'], e['y']):
                e['armed'] = True

    def note_dismiss(self, pos, now):
        """판단 못 한 dismiss 기록 → 이 자리에서 창 안 횟수 (이번 포함). 위치 모름이면 0."""
        self.dismissed = [d for d in self.dismissed if now - d[2] <= self.repeat_window_sec]
        if pos is None:
            return 0
        self.dismissed.append((pos[0], pos[1], now))
        return sum(1 for x, y, _ in self.dismissed if self._near(pos, x, y))

    def repeated(self, n):
        return n >= self.repeat_n

    def forget_dismisses(self, pos):
        self.dismissed = [d for d in self.dismissed if not self._near(pos, d[0], d[1])]

"""순찰: 순찰 지점 목록을 go_to 로 차례로 돌고, 도착하면 dwell_sec 동안 머문 뒤 다음 지점으로.

블로킹 루프(while 도착할 때까지 기다림)가 아니라 tick() 을 타이머로 0.2초마다 부르는 '작은 상태기계'다.
그래야 같은 노드에서 heartbeat 전송·명령 처리·(Step 5) 응급 전환이 순찰과 동시에 돌아간다.

    단계(phase):  start ─▶ going ──arrived──▶ dwelling ──dwell 끝──▶ (다음 지점) start
                             └──failed──▶ retry_wait ──retry_wait_sec 뒤──▶ (다음 지점) start
    stop() 하면 이동을 취소하고 멈춘다 (응급 전환 때 Step 5 상태기계가 부름). resume() 은 멈춘 지점부터 다시.
"""
import time

from tb3_nav.go_to import ARRIVED, FAILED, IDLE, MOVING


class Patrol:
    def __init__(self, nav, points, dwell_sec=5.0, retry_wait_sec=3.0, logger=None):
        """points: 방 이름(str) 또는 (x, y, yaw) 의 리스트."""
        if not points:
            raise ValueError('순찰 지점이 비어 있음')
        self.nav = nav
        self.points = list(points)
        self.dwell_sec = dwell_sec
        self.retry_wait_sec = retry_wait_sec
        self.log = logger or (lambda msg: None)

        self.active = False
        self.phase = 'stopped'
        self.idx = 0
        self._until = 0.0
        self.stats = {'arrived': 0, 'failed': 0, 'laps': 0, 'consecutive_failures': 0,
                      'last_arrived_mono': None}

    @property
    def current(self):
        return self.points[self.idx]

    def resume(self):
        if not self.active:
            self.active = True
            self.phase = 'start'
            self.log(f'순찰 시작/재개: {self._name(self.current)} 부터')

    def stop(self):
        """순찰 중단 (이동 중이면 취소). 다음 resume 때 같은 지점부터."""
        if self.active:
            self.active = False
            self.phase = 'stopped'
            self.nav.cancel()
            self.log('순찰 중단')

    def tick(self):
        if not self.active:
            return
        now = time.monotonic()
        if self.phase == 'start':
            p = self.current
            if isinstance(p, str):
                self.nav.go_to(p)
            else:
                self.nav.go_to((p[0], p[1]), yaw=p[2] if len(p) > 2 else None)
            # go_to 가 즉시 실패(없는 방, NAV2 없음)하면 state 가 바로 failed → 아래 going 에서 처리
            self.phase = 'going'
        elif self.phase == 'going':
            st = self.nav.state
            if st == ARRIVED:
                self.stats['arrived'] += 1
                self.stats['consecutive_failures'] = 0
                self.stats['last_arrived_mono'] = now
                self.phase = 'dwelling'
                self._until = now + self.dwell_sec
            elif st == FAILED:
                self.stats['failed'] += 1
                self.stats['consecutive_failures'] += 1
                self.log(f'순찰 지점 {self._name(self.current)} 실패({self.nav.error}) → '
                         f'{self.retry_wait_sec:.0f}초 뒤 다음 지점')
                self.phase = 'retry_wait'
                self._until = now + self.retry_wait_sec
            elif st == IDLE:
                # 누가 밖에서 cancel() 했는데 순찰은 active → 같은 지점으로 다시 출발
                self.phase = 'start'
            # MOVING 이면 기다림
        elif self.phase in ('dwelling', 'retry_wait'):
            if now >= self._until:
                self._advance()

    def _advance(self):
        self.idx = (self.idx + 1) % len(self.points)
        if self.idx == 0:
            self.stats['laps'] += 1
            self.log(f'순찰 {self.stats["laps"]}바퀴 완료 (도착 {self.stats["arrived"]}, '
                     f'실패 {self.stats["failed"]})')
        self.phase = 'start'

    @staticmethod
    def _name(p):
        return p if isinstance(p, str) else f'({p[0]:.2f}, {p[1]:.2f})'


__all__ = ['Patrol', 'ARRIVED', 'FAILED', 'IDLE', 'MOVING']

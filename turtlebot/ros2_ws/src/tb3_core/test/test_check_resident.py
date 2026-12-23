"""활동 미감지 출동(check_resident) 방 탐색 단위 시험 (interface G절).

    cd ros2_ws/src/tb3_core && python -m pytest -q test
"""
from tb3_core.emergency import EmergencyConfig, EmergencyFlow
from tb3_core.events import Incident

PLAN = [('living', (-0.2, 0.0, None)), ('bedroom', (1.4, -0.3, None))]


def _pick(target, dist, n, avoid=()):
    return [(target[0] - dist, target[1], 0.0)][:n]


class Sim:
    """흐름을 0.2초씩 돌리는 간단한 세계: go_to 는 다음 tick 에 도착, spin 은 tick 마다 0.1rad."""

    def __init__(self, flow):
        self.f, self.t, self.yaw, self.nav, self.acts = flow, 0.0, 0.0, 'idle', []

    def run(self, sec, obs=None, ground=None):
        for _ in range(int(sec / 0.2)):
            a = self.f.step(self.t, nav_state=self.nav, obs=obs, pose=(0.0, 0.0, self.yaw), pick=_pick,
                            ground=ground)
            self.nav = 'moving' if any(x[0] == 'go_to' for x in a) else ('arrived' if self.nav == 'moving' else self.nav)
            if self.f.phase == 'spinning':
                self.yaw += 0.1
            self.acts += a
            self.t += 0.2
        return self.acts


def _events(acts):
    return [(a[1], a[2]) for a in acts if a[0] == 'event']


def _gotos(acts):
    return [(round(a[1], 2), round(a[2], 2)) for a in acts if a[0] == 'go_to']


def test_no_one_home_checks_rooms_in_order_then_not_found():
    f = EmergencyFlow(None, rooms_plan=PLAN, cfg=EmergencyConfig(look_sec=1.0))
    acts = Sim(f).run(120)
    assert _gotos(acts) == [(-0.2, 0.0), (1.4, -0.3)]                 # 거실 → 침실
    assert any(a[0] == 'spin' for a in acts)                           # 방마다 360°
    ev = _events(acts)
    assert ev[-1] == ('person_not_found', {'detail': {'checked_rooms': ['living', 'bedroom']}})
    assert f.phase == 'not_found'


def test_person_seen_in_second_room_is_approached_then_found():
    f = EmergencyFlow(None, rooms_plan=PLAN, cfg=EmergencyConfig(look_sec=1.0))
    sim = Sim(f)
    for _ in range(600):                                # 거실: 아무도 없음 → 침실에서 둘러보기 시작할 때까지
        if f.room == 'bedroom' and f.phase == 'looking':
            break
        sim.run(0.2)
    assert f.room == 'bedroom' and f.phase == 'looking'
    person = {'detected': True, 'confidence': 0.8, 'posture': 'lying', 'activity': 'stationary'}
    acts = sim.run(3, obs=person, ground=('floor', (1.6, -0.5)))
    assert f.target == (1.6, -0.5) and f.room_mode is False            # 본 사람 위치로 경로 A 접근
    assert _gotos(acts)[-1] == (0.9, -0.5)                             # 사람에서 approach_dist 0.7m
    acts = sim.run(5, obs=person, ground=('floor', (1.6, -0.5)))
    found = [e for e in _events(acts) if e[0] == 'person_found']
    assert found and found[0][1]['evidence']['surface'] == 'floor'
    assert f.checked_rooms == ['living']


def test_person_on_bed_reports_furniture():
    f = EmergencyFlow(None, rooms_plan=PLAN[1:], cfg=EmergencyConfig(look_sec=1.0))
    person = {'detected': True, 'confidence': 0.8, 'posture': 'lying', 'activity': 'moving'}
    acts = Sim(f).run(10, obs=person, ground=('furniture', (1.75, 0.7)))
    ev = [e for e in _events(acts) if e[0] == 'person_found']
    assert ev[0][1]['evidence'] == {'posture': 'lying', 'surface': 'furniture', 'activity': 'moving',
                                    'voice_response': 'unknown'}


def test_path_a_not_found_has_no_checked_rooms():
    f = EmergencyFlow((1.0, 0.0), cfg=EmergencyConfig(look_sec=1.0))
    acts = Sim(f).run(120)
    assert _events(acts)[-1] == ('person_not_found', {})               # 기존 경로 A 그대로 (detail null)


def test_activity_alarm_source_accepted():
    inc = Incident('evt-20261214-0001', 'activity_alarm', 'tb3-01', 'home-01')
    body = inc.event('emergency_started', severity='suspected', abnormal_type='unresponsive', mode='emergency',
                     pose=None, room=None)
    assert body['source'] == 'activity_alarm' and body['target'] is None


def test_bed_person_without_ground_point_gets_estimated_position():
    f = EmergencyFlow(None, rooms_plan=PLAN[1:], cfg=EmergencyConfig(look_sec=1.0))
    person = {'detected': True, 'confidence': 0.8, 'posture': 'lying', 'activity': 'moving'}
    acts = Sim(f).run(10, obs=person, ground=('furniture', None))
    found = [a for a in acts if a[0] == 'found']
    assert found and found[0][1] is not None                          # 위치 None 으로 사진 단계에 가지 않음


def test_upgrade_tolerates_short_vision_dropouts():
    f = EmergencyFlow((1.0, 0.0), known_person=True)
    t, ups = 0.0, []
    for i in range(80):                               # 16초. 2초마다 한 tick 끊김 (비전 프레임 놓침)
        still = i % 10 != 9
        ups += [a for a in f.step(t, nav_state='arrived', obs={'posture': 'lying'}, pose=None, pick=_pick,
                                   still_floor_lying=still) if a[0] == 'upgrade']
        t += 0.2
        if ups:
            break
    assert ups and t < 12.0                           # 짧은 끊김이 있어도 약 10~11초에 격상


def test_upgrade_waits_when_long_gap_in_window():
    f = EmergencyFlow((1.0, 0.0), known_person=True)
    t, ups = 0.0, []
    for i in range(150):                              # 6초 정지 → 4초 끊김(일어나려 함) → 다시 정지
        still = not (30 <= i < 50)
        ups += [a for a in f.step(t, nav_state='arrived', obs={'posture': 'lying'}, pose=None, pick=_pick,
                                   still_floor_lying=still) if a[0] == 'upgrade']
        t += 0.2
        if ups:
            break
    assert ups and t > 16.0                           # 최근 10초 중 70%가 다시 채워질 때까지 격상 안 함


def test_upgrade_with_flickering_activity():
    f = EmergencyFlow((1.0, 0.0), known_person=True)
    t, ups = 0.0, []
    for i in range(100):                              # 4 tick 중 1 tick 은 조건 깨짐 (activity unknown/moving 흔들림 = 75%)
        ups += [a for a in f.step(t, nav_state='arrived', obs={'posture': 'lying'}, pose=None, pick=_pick,
                                   still_floor_lying=i % 4 != 3) if a[0] == 'upgrade']
        t += 0.2
        if ups:
            break
    assert ups and t < 11.0

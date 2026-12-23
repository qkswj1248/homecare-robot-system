from tb3_core.emergency import EmergencyConfig, EmergencyFlow
from tb3_core.lights import Lights, dispatch_clip_for, is_night


def test_is_night_wraps_midnight():
    assert is_night(23) and is_night(0) and is_night(5)
    assert not is_night(6) and not is_night(12) and not is_night(21)
    assert is_night(13, 12, 14) and not is_night(14, 12, 14)
    assert not is_night(3, 0, 0)


def test_light_only_for_path_a_at_night():
    L = Lights()
    assert L.update(emergency=False, source=None, night=True, dark=True) == []
    # 경로 B(순찰 중 발견)는 밤이어도 조명을 켜지 않는다 (촬영 LED 만)
    assert L.update(emergency=True, source='robot_camera', night=True, dark=True) == [('rec', True)]
    L = Lights()
    assert L.update(emergency=True, source='simulation', night=False, dark=False) == [('rec', True)]
    assert L.update(emergency=True, source='simulation', night=False, dark=True) == [('light', True)]
    # 켜서 밝아져도(dark 풀림) 응급이 끝날 때까지 유지
    assert L.update(emergency=True, source='simulation', night=False, dark=False) == []
    assert set(L.update(emergency=False, source=None, night=False, dark=False)) == {('light', False), ('rec', False)}


def test_light_disabled_by_config():
    L = Lights(night_light=False)
    assert L.update(emergency=True, source='simulation', night=True, dark=True) == [('rec', True)]


def _run_not_found(dark):
    cfg = EmergencyConfig(settle_sec=0.0, look_sec=1.0, alt_count=0)
    f = EmergencyFlow((1.0, 0.0), cfg=cfg)
    pick = lambda target, dist, n, avoid: [] if avoid else [(0.3, 0.0, 0.0)]  # noqa: E731
    obs = {'detected': None, 'observation_quality': 'unavailable', 'too_dark': True} if dark else \
          {'detected': False, 'observation_quality': 'valid'}
    t, acts_all = 0.0, []
    f.step(t, nav_state='idle', obs=obs, pose=(0, 0, 0), pick=pick)
    acts_all += f.step(t, nav_state='arrived', obs=obs, pose=(0.3, 0, 0), pick=pick)
    yaw = 0.0
    while f.phase != 'not_found' and t < 60:
        t += 0.2
        if f.phase == 'spinning':
            yaw += 0.1
        acts_all += f.step(t, nav_state='arrived', obs=obs, pose=(0.3, 0, yaw), pick=pick)
    return [a for a in acts_all if a[0] == 'event' and a[1] == 'person_not_found']


def test_not_found_in_dark_says_too_dark():
    ev = _run_not_found(dark=True)
    assert ev and ev[0][2] == {'detail': {'reason': 'too_dark'}}


def test_not_found_in_light_has_no_reason():
    ev = _run_not_found(dark=False)
    assert ev and ev[0][2] == {}


def test_rec_led_follows_sending():
    """interface H절: 촬영 LED 는 응급 중이라도 영상을 보내기 시작한 뒤에만 켠다."""
    L = Lights()
    assert L.update(emergency=True, source='activity_alarm', night=False, dark=False, sending=False) == []
    assert L.update(emergency=True, source='activity_alarm', night=False, dark=False, sending=True) == [('rec', True)]
    assert L.update(emergency=False, source=None, night=False, dark=False, sending=False) == [('rec', False)]


def test_dispatch_clip_for_sources_and_resume():
    """출동 음성 고지는 경로 A(simulation)·활동 미감지(activity_alarm) 최초 출동 때만 내고 경로 B·재시작 복구는 제외한다."""
    sources = ('simulation', 'activity_alarm')
    assert dispatch_clip_for('simulation', sources, 'dispatch_notice') == 'dispatch_notice'
    assert dispatch_clip_for('activity_alarm', sources, 'dispatch_notice') == 'dispatch_notice'
    assert dispatch_clip_for('robot_camera', sources, 'dispatch_notice') is None
    assert dispatch_clip_for('simulation', sources, 'dispatch_notice', resumed=True) is None
    assert dispatch_clip_for('simulation', (), 'dispatch_notice') is None
    assert dispatch_clip_for('simulation', sources, '') is None

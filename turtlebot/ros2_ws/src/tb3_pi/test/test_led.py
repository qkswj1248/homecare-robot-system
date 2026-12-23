"""녹화 표시 LED 제어기(tb3_pi.led) 단위 테스트 (ROS·실물 GPIO 불필요)."""
from __future__ import annotations

import pytest

from tb3_pi.led import GpiodLedBackend, LedController, raw_level


class FakeBackend:
    def __init__(self, *, fail_on_write: bool = False) -> None:
        self.writes: list[int] = []
        self.closed = False
        self.fail_on_write = fail_on_write

    def write(self, level: int) -> None:
        if self.fail_on_write:
            raise OSError('GPIO write failed')
        self.writes.append(level)

    def close(self) -> None:
        self.closed = True


def test_transitions_ignore_duplicates_and_turn_off_on_close():
    """시작 시 0 기록 → 켬/끔 전이 때만 기록하고 중복 값은 무시 → 종료 시 반드시 0 기록 후 닫는다."""
    fb = FakeBackend()
    infos: list[str] = []
    ctrl = LedController(pin=18, active_high=True, backend_mode='gpiod', backend=fb, info_fn=infos.append)

    # 시작 시 강제 소등 1회
    assert fb.writes == [0]
    assert ctrl.state is False

    # 처음 False 가 들어오면 이미 꺼져 있으므로 무시
    assert ctrl.set(False) is False
    assert fb.writes == [0] and infos == []

    # True 전이 → 1 기록, 반복 True 는 무시
    assert ctrl.set(True) is True
    assert fb.writes == [0, 1] and len(infos) == 1
    assert ctrl.set(True) is False
    assert fb.writes == [0, 1] and len(infos) == 1

    # False 전이 → 0 기록, 반복 False 는 무시
    assert ctrl.set(False) is True
    assert fb.writes == [0, 1, 0] and len(infos) == 2
    assert ctrl.set(False) is False
    assert fb.writes == [0, 1, 0]

    # 다시 켠 상태에서 close() 하면 반드시 0 을 기록해 끈 뒤 백엔드를 닫음
    assert ctrl.set(True) is True
    assert fb.writes == [0, 1, 0, 1]
    ctrl.close()
    assert ctrl.state is False
    assert fb.writes == [0, 1, 0, 1, 0]
    assert fb.closed is True

    # 닫힌 뒤에는 추가 호출 무시
    ctrl.close()
    assert ctrl.set(True) is False
    assert fb.writes == [0, 1, 0, 1, 0]


def test_active_low_polarity_inverts_all_levels():
    """led_active_high=False(active_low)일 때 초기 소등·켬·종료 소등 레벨이 모두 반전(끔=1, 켬=0)된다."""
    assert raw_level(False, active_high=False) == 1
    assert raw_level(True, active_high=False) == 0

    fb = FakeBackend()
    ctrl = LedController(pin=18, active_high=False, backend_mode='gpiod', backend=fb)
    assert fb.writes == [1]  # 시작 시 소등 = HIGH(1)

    assert ctrl.set(True) is True
    assert fb.writes == [1, 0]  # 켬 = LOW(0)

    ctrl.close()
    assert fb.writes == [1, 0, 1]  # 종료 시 소등 = HIGH(1)


def test_open_or_write_failure_falls_back_to_log_without_raising():
    """GPIO 열기 실패(권한·미설치) 및 쓰기 실패 시 오류 로그를 남기고 log 백엔드로 내려가 계속 돈다."""
    errs: list[str] = []
    infos: list[str] = []

    def failing_factory(pin: int, init_lvl: int):
        raise PermissionError('/dev/gpiochip0 permission denied')

    ctrl = LedController(
        pin=18,
        backend_mode='gpiod',
        backend_factory=failing_factory,
        info_fn=infos.append,
        error_fn=errs.append,
    )
    assert ctrl.backend_name == 'log'
    assert len(errs) == 1 and 'log 백엔드' in errs[0]

    # 폴백 뒤에도 예외 없이 상태 전이와 로그가 정상 동작
    assert ctrl.set(True) is True
    assert any('녹화 LED(log): 켬' in m for m in infos)
    ctrl.close()
    assert ctrl.state is False

    # 열기는 됐으나 쓰기 도중 실패하는 경우도 log 로 폴백
    errs2: list[str] = []
    fb_broken = FakeBackend(fail_on_write=True)
    ctrl2 = LedController(pin=18, backend_mode='gpiod', backend=fb_broken, error_fn=errs2.append)
    assert ctrl2.backend_name == 'log'
    assert len(errs2) == 1 and fb_broken.closed is True
    assert ctrl2.set(True) is True


def test_gpiod_v1_mock_and_v2_api_detection():
    """libgpiod v1 API 호출 규약을 검증하고, v2 API 모듈이면 알아보기 쉬운 RuntimeError 를 낸다."""
    events: list[tuple] = []

    class FakeV1Line:
        def request(self, *, consumer, type, default_vals):
            events.append(('request', consumer, type, default_vals))

        def set_value(self, val):
            events.append(('set_value', val))

        def release(self):
            events.append(('release',))

    class FakeV1Chip:
        def __init__(self, name):
            events.append(('chip', name))

        def get_line(self, pin):
            events.append(('get_line', pin))
            return FakeV1Line()

        def close(self):
            events.append(('close',))

    fake_v1 = type('FakeGpiodV1', (), {'Chip': FakeV1Chip, 'LINE_REQ_DIR_OUT': 2})()
    b = GpiodLedBackend(pin=18, chip_name='gpiochip0', initial_level=0, gpiod_module=fake_v1)
    b.write(1)
    b.write(0)
    b.close()
    assert events == [
        ('chip', 'gpiochip0'),
        ('get_line', 18),
        ('request', 'tb3_led', 2, [0]),
        ('set_value', 1),
        ('set_value', 0),
        ('release',),
        ('close',),
    ]

    # LINE_REQ_DIR_OUT / get_line 이 없는 libgpiod v2 모듈 모사
    fake_v2 = type('FakeGpiodV2', (), {'Chip': object, 'request_lines': lambda *a, **k: None})()
    with pytest.raises(RuntimeError, match='v2'):
        GpiodLedBackend(pin=18, gpiod_module=fake_v2)

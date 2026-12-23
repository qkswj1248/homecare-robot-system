"""녹화 표시 LED 제어기 및 백엔드 (ROS·gpiod 무관 순수 파이썬).

Ubuntu 22.04 의 python3-libgpiod v1 API 를 기본 백엔드로 쓰되, 모듈 최상위에서는 gpiod 를
import 하지 않는다(Windows 단위 테스트 호환 및 미설치 환경 폴백).
- 시작 시와 종료 시(close) 반드시 LED 를 끈다.
- 같은 논리 상태(True/False)가 반복되면 GPIO 쓰기와 로그를 모두 생략한다.
- GPIO 열기·쓰기에 실패하거나 libgpiod v2 API 가 감지되면 오류 로그를 남기고 log 백엔드로 내려가 계속 돈다.
"""
from __future__ import annotations

from typing import Callable


def raw_level(on: bool, active_high: bool = True) -> int:
    """논리 상태(on) → GPIO 출력 레벨(0 또는 1)."""
    if active_high:
        return 1 if on else 0
    return 0 if on else 1


class LogLedBackend:
    """시뮬·노트북·폴백용 가상 LED 백엔드."""

    def write(self, level: int) -> None:
        pass

    def close(self) -> None:
        pass


class GpiodLedBackend:
    """Ubuntu 22.04 python3-libgpiod v1 백엔드."""

    def __init__(
        self,
        pin: int = 18,
        chip_name: str = 'gpiochip0',
        consumer: str = 'tb3_led',
        initial_level: int = 0,
        gpiod_module=None,
    ) -> None:
        mod = gpiod_module
        if mod is None:
            import gpiod as mod  # type: ignore[no-redef]

        if not hasattr(mod, 'Chip') or not hasattr(mod, 'LINE_REQ_DIR_OUT'):
            raise RuntimeError(
                'libgpiod v2 API 가 감지되었습니다. Ubuntu 22.04 apt 의 python3-libgpiod '
                '(v1 API: Chip.get_line / LINE_REQ_DIR_OUT) 를 설치하세요.'
            )

        chip = mod.Chip(chip_name)
        if not hasattr(chip, 'get_line'):
            if hasattr(chip, 'close'):
                chip.close()
            raise RuntimeError(
                'libgpiod v2 Chip API 가 감지되었습니다. python3-libgpiod v1 API (Chip.get_line) 가 필요합니다.'
            )

        line = chip.get_line(int(pin))
        line.request(
            consumer=consumer,
            type=mod.LINE_REQ_DIR_OUT,
            default_vals=[int(initial_level)],
        )
        self._chip = chip
        self._line = line

    def write(self, level: int) -> None:
        self._line.set_value(int(level))

    def close(self) -> None:
        line, self._line = self._line, None
        chip, self._chip = self._chip, None
        if line is not None and hasattr(line, 'release'):
            try:
                line.release()
            except Exception:
                pass
        if chip is not None and hasattr(chip, 'close'):
            try:
                chip.close()
            except Exception:
                pass


class LedController:
    """상태 변화 필터링·active_low 반전·실패 시 log 폴백·종료 시 강제 소등을 담당하는 제어기."""

    def __init__(
        self,
        *,
        pin: int = 18,
        active_high: bool = True,
        backend_mode: str = 'gpiod',
        chip_name: str = 'gpiochip0',
        backend=None,
        backend_factory: Callable[[int, int], object] | None = None,
        info_fn: Callable[[str], None] | None = None,
        error_fn: Callable[[str], None] | None = None,
    ) -> None:
        self.pin = int(pin)
        self.active_high = bool(active_high)
        self.info = info_fn or (lambda msg: None)
        self.error = error_fn or (lambda msg: None)

        mode = (backend_mode or 'gpiod').strip()
        if mode == 'real':
            mode = 'gpiod'
        elif mode not in ('gpiod', 'log'):
            self.error(f'알 수 없는 LED backend={mode!r} → log 백엔드로 대체')
            mode = 'log'

        off_lvl = raw_level(False, self.active_high)
        if backend is not None:
            self._backend = backend
            self.backend_name = mode
        elif mode == 'log':
            self._backend = LogLedBackend()
            self.backend_name = 'log'
        else:
            try:
                if backend_factory is not None:
                    self._backend = backend_factory(self.pin, off_lvl)
                else:
                    self._backend = GpiodLedBackend(
                        pin=self.pin,
                        chip_name=chip_name,
                        initial_level=off_lvl,
                    )
                self.backend_name = 'gpiod'
            except Exception as e:
                self.error(f'GPIO 열기 실패(pin={self.pin}, chip={chip_name}): {e} → log 백엔드로 전환')
                self._backend = LogLedBackend()
                self.backend_name = 'log'

        self.state: bool = False
        self._closed: bool = False
        # 시작 시 반드시 소등 상태로 맞춤
        self._write_raw(off_lvl)

    def _write_raw(self, level: int) -> None:
        try:
            self._backend.write(level)
        except Exception as e:
            self.error(f'GPIO 쓰기 실패(pin={self.pin}): {e} → log 백엔드로 전환')
            try:
                self._backend.close()
            except Exception:
                pass
            self._backend = LogLedBackend()
            self.backend_name = 'log'

    def set(self, on: bool) -> bool:
        """논리 상태를 갱신한다. 이전 값과 다를 때만 백엔드에 쓰고 True 를 돌려준다."""
        target = bool(on)
        if self._closed or target == self.state:
            return False
        self.state = target
        self._write_raw(raw_level(target, self.active_high))
        self.info(f'녹화 LED({self.backend_name}): {"켬" if target else "끔"}')
        return True

    def close(self) -> None:
        """노드 종료 시 반드시 LED 를 끄고 리소스를 해제한다."""
        if self._closed:
            return
        was_on = self.state
        self.state = False
        self._write_raw(raw_level(False, self.active_high))
        if was_on:
            self.info(f'녹화 LED({self.backend_name}): 끔 (종료)')
        try:
            self._backend.close()
        except Exception:
            pass
        self._closed = True

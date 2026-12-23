"""음성 클립 해석 및 비차단 WAV 재생기 (ROS·yaml 무관 순수 파이썬).

/tb3/speech 로 들어오는 클립 키(예: 'med_reminder', 'dispatch_notice')를 WAV 파일 경로로 바꾸고,
aplay 서브프로세스(또는 시뮬·노트북용 log 모드)로 재생한다.
- 모르는 키·없는 파일: 재생하지 않고 경고 로그만 남긴다.
- 최신 우선: 재생 중 새 유효 클립이 오면 기존 재생을 끊고 새 클립을 바로 재생한다(큐 없음).
- aplay 미설치·실패: 경고 로그를 한 번만 남기고 예외를 밖으로 던지지 않는다.
"""
from __future__ import annotations

from dataclasses import dataclass
import os
import subprocess
from typing import Callable


DEFAULT_CLIPS: dict[str, dict[str, str]] = {
    'med_reminder': {
        'file': 'med_reminder.wav',
        'text': '약 드실 시간입니다',
    },
    'dispatch_notice': {
        'file': 'dispatch_notice.wav',
        'text': '안심 로봇이 확인하러 갑니다',
    },
}


@dataclass(frozen=True)
class ClipInfo:
    """해석된 음성 클립 정보."""

    key: str
    path: str
    text: str


def build_aplay_cmd(wav_path: str, audio_device: str = '') -> list[str]:
    """aplay 실행 인자 목록을 만든다. audio_device 가 비어 있으면 기본 장치를 쓴다."""
    dev = (audio_device or '').strip()
    if dev:
        return ['aplay', '-q', '-D', dev, wav_path]
    return ['aplay', '-q', wav_path]


def resolve_clip(
    key: str,
    clips: dict[str, dict[str, str]],
    sounds_dir: str,
) -> tuple[ClipInfo | None, str | None]:
    """클립 키 → (ClipInfo, 오류 문자열). 정상이면 오류는 None, 실패면 ClipInfo 는 None."""
    k = (key or '').strip()
    if not k or k not in clips:
        return None, f'모르는 음성 클립 키: {k!r}'
    entry = clips[k] or {}
    fname = str(entry.get('file') or '').strip()
    if not fname:
        return None, f'음성 클립 파일 설정 없음: {k}'
    path = fname if os.path.isabs(fname) else os.path.join(sounds_dir, fname)
    if not os.path.isfile(path):
        return None, f'음성 파일 없음: {k} ({path})'
    text = str(entry.get('text') or '')
    return ClipInfo(key=k, path=path, text=text), None


def _default_popen(cmd: list[str]):
    return subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


class SpeechPlayer:
    """클립 키 기반 비차단 음성 재생기 (최신 우선, 큐 없음)."""

    def __init__(
        self,
        clips: dict[str, dict[str, str]],
        sounds_dir: str,
        *,
        player: str = 'aplay',
        audio_device: str = '',
        popen_fn: Callable[[list[str]], object] = _default_popen,
        info_fn: Callable[[str], None] | None = None,
        warn_fn: Callable[[str], None] | None = None,
    ) -> None:
        self.clips = {k: dict(v) for k, v in (clips or {}).items()}
        self.sounds_dir = sounds_dir
        self.info = info_fn or (lambda msg: None)
        self.warn = warn_fn or (lambda msg: None)
        if player not in ('aplay', 'log'):
            self.warn(f'알 수 없는 player={player!r} → log 모드로 대체')
            player = 'log'
        self.player = player
        self.audio_device = (audio_device or '').strip()
        self._popen = popen_fn
        self._proc = None
        self._terminated_by_us = False
        self._warned_player_error = False

    def _warn_player_once(self, msg: str) -> None:
        if not self._warned_player_error:
            self._warned_player_error = True
            self.warn(msg)

    def _check_prev_proc(self) -> None:
        if self._proc is None:
            return
        rc = self._proc.poll()
        if rc is None:
            return
        if rc != 0 and not self._terminated_by_us:
            self._warn_player_once(f'aplay 비정상 종료 (code={rc}, 이후 경고 생략)')
        self._proc = None
        self._terminated_by_us = False

    def stop(self) -> None:
        """현재 재생 중인 프로세스가 있으면 즉시 종료한다."""
        if self._proc is None:
            return
        if self._proc.poll() is None:
            self._terminated_by_us = True
            try:
                self._proc.terminate()
                if hasattr(self._proc, 'wait'):
                    try:
                        self._proc.wait(timeout=0.2)
                    except Exception:
                        if hasattr(self._proc, 'kill'):
                            self._proc.kill()
            except OSError:
                pass
        self._proc = None

    def close(self) -> None:
        self.stop()

    def play(self, key: str) -> bool:
        """클립 키를 받아 재생한다. 성공(log 모드 포함) 시 True, 무시·실패 시 False."""
        self._check_prev_proc()
        clip, err = resolve_clip(key, self.clips, self.sounds_dir)
        if err is not None or clip is None:
            self.warn(err or '음성 클립 해석 실패')
            return False

        suffix = f' ("{clip.text}")' if clip.text else ''
        if self.player == 'log':
            self.info(f'재생(log): {clip.key}{suffix}')
            return True

        # 최신 우선: 이전 재생이 돌고 있으면 끊고 새 클립을 바로 재생
        self.stop()
        cmd = build_aplay_cmd(clip.path, self.audio_device)
        try:
            self._proc = self._popen(cmd)
            self._terminated_by_us = False
        except OSError as e:
            self._proc = None
            self._warn_player_once(f'aplay 실행 실패 (이후 경고 생략): {e}')
            return False

        self.info(f'재생(aplay): {clip.key}{suffix}')
        return True

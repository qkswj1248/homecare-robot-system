#!/usr/bin/env python3
"""자리표시 음성 WAV 파일 생성 스크립트 (표준 라이브러리 wave 만 사용).

실제 음성 녹음본이 준비되면 같은 파일 이름으로 ros2_ws/src/tb3_pi/sounds/*.wav 를 덮어쓰면 된다.
형식: 22050Hz, mono(1ch), 16-bit PCM, 약 1.0초. 클립 키마다 음 높이를 다르게 구성한다.
"""
from __future__ import annotations

import math
import os
import struct
import wave

SAMPLE_RATE = 22050
AMP = 14000  # int16 최대 32767 의 약 43% (클리핑 방지)

# 클립별 (주파수 Hz, 길이 초) 구간 정의 — 합계 1.0초, 키마다 다른 음 높이
TONES: dict[str, list[tuple[float, float]]] = {
    # 복약 알림: 부드러운 상승 2음 (도5 → 미5)
    'med_reminder.wav': [(523.25, 0.45), (0.0, 0.10), (659.25, 0.45)],
    # 출동 고지: 또렷한 주의 2음 (라5 → 파#5)
    'dispatch_notice.wav': [(880.00, 0.45), (0.0, 0.10), (739.99, 0.45)],
}


def synth_segments(segments: list[tuple[float, float]], rate: int = SAMPLE_RATE) -> bytes:
    """주파수·길이 구간 목록을 받아 팝 노이즈 없는 16-bit PCM 바이트열을 만든다."""
    fade = int(rate * 0.015)  # 구간 양 끝 15ms 페이드 인/아웃
    buf = bytearray()
    for freq, dur in segments:
        n = int(round(rate * dur))
        for i in range(n):
            if freq <= 0.0:
                val = 0
            else:
                env = 1.0
                if i < fade:
                    env = i / fade
                elif n - 1 - i < fade:
                    env = (n - 1 - i) / fade
                val = int(round(AMP * env * math.sin(2.0 * math.pi * freq * i / rate)))
            buf.extend(struct.pack('<h', max(-32768, min(32767, val))))
    return bytes(buf)


def write_wav(path: str, pcm: bytes, rate: int = SAMPLE_RATE) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with wave.open(path, 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(rate)
        wf.writeframes(pcm)


def generate_all(out_dir: str | None = None) -> list[str]:
    if out_dir is None:
        here = os.path.dirname(os.path.abspath(__file__))
        out_dir = os.path.normpath(os.path.join(here, '..', 'ros2_ws', 'src', 'tb3_pi', 'sounds'))
    written = []
    for fname, segs in TONES.items():
        path = os.path.join(out_dir, fname)
        write_wav(path, synth_segments(segs))
        written.append(path)
    return written


def main() -> None:
    for p in generate_all():
        print(f'생성 완료: {p}')


if __name__ == '__main__':
    main()

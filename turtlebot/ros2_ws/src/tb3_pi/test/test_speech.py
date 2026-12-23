"""음성 클립 해석·명령 구성·최신 우선 재생 단위 테스트 (ROS·aplay 불필요)."""
from __future__ import annotations

import os
import wave

from tb3_pi.speech import DEFAULT_CLIPS, SpeechPlayer, build_aplay_cmd, resolve_clip


class FakeProc:
    """subprocess.Popen 대역."""

    def __init__(self, cmd: list[str], running: bool = True, rc: int = 0) -> None:
        self.cmd = cmd
        self.running = running
        self.rc = rc
        self.terminated = False
        self.waited = False

    def poll(self):
        return None if self.running else self.rc

    def terminate(self) -> None:
        self.terminated = True
        self.running = False
        self.rc = -15

    def wait(self, timeout: float | None = None) -> int:
        self.waited = True
        return self.rc


def _make_sounds(tmp_path) -> str:
    d = tmp_path / 'sounds'
    d.mkdir()
    (d / 'med_reminder.wav').write_bytes(b'RIFF....WAVE')
    (d / 'dispatch_notice.wav').write_bytes(b'RIFF....WAVE')
    return str(d)


def test_resolve_clip_known_unknown_and_missing(tmp_path):
    """키 해석: 등록된 키, 모르는 키, 설정은 있으나 파일이 없는 경우."""
    sounds_dir = _make_sounds(tmp_path)
    clips = dict(DEFAULT_CLIPS, missing_file={'file': 'not_there.wav', 'text': '없는 파일'})

    c, err = resolve_clip('med_reminder', clips, sounds_dir)
    assert err is None and c is not None
    assert c.key == 'med_reminder'
    assert c.text == '약 드실 시간입니다'
    assert c.path == os.path.join(sounds_dir, 'med_reminder.wav')

    c_unk, err_unk = resolve_clip('unknown_key', clips, sounds_dir)
    assert c_unk is None and err_unk is not None and 'unknown_key' in err_unk

    c_empty, err_empty = resolve_clip('   ', clips, sounds_dir)
    assert c_empty is None and err_empty is not None

    c_miss, err_miss = resolve_clip('missing_file', clips, sounds_dir)
    assert c_miss is None and err_miss is not None and 'not_there.wav' in err_miss


def test_build_aplay_cmd_with_and_without_device():
    """aplay 명령 인자 구성: 기본 장치 vs -D 지정 장치."""
    assert build_aplay_cmd('/tmp/a.wav') == ['aplay', '-q', '/tmp/a.wav']
    assert build_aplay_cmd('/tmp/a.wav', '   ') == ['aplay', '-q', '/tmp/a.wav']
    assert build_aplay_cmd('/tmp/a.wav', 'plughw:1,0') == ['aplay', '-q', '-D', 'plughw:1,0', '/tmp/a.wav']


def test_latest_wins_terminates_running_process_and_ignores_bad_key(tmp_path):
    """재생 중 새 키가 오면 기존 재생을 끊고 새 것을 틀며(최신 우선), 모르는 키는 기존 재생을 끊지 않는다."""
    sounds_dir = _make_sounds(tmp_path)
    procs: list[FakeProc] = []
    warns: list[str] = []
    infos: list[str] = []

    def fake_popen(cmd: list[str]) -> FakeProc:
        p = FakeProc(cmd, running=True)
        procs.append(p)
        return p

    sp = SpeechPlayer(
        DEFAULT_CLIPS,
        sounds_dir,
        player='aplay',
        audio_device='plughw:1,0',
        popen_fn=fake_popen,
        info_fn=infos.append,
        warn_fn=warns.append,
    )

    assert sp.play('med_reminder') is True
    assert len(procs) == 1 and procs[0].running is True
    assert procs[0].cmd == ['aplay', '-q', '-D', 'plughw:1,0', os.path.join(sounds_dir, 'med_reminder.wav')]

    # 재생 중 모르는 키가 오면 경고만 남기고 현재 재생은 끊지 않음
    assert sp.play('no_such_clip') is False
    assert len(warns) == 1 and procs[0].terminated is False

    # 재생 중 새 유효 키가 오면 이전 프로세스를 terminate 하고 새 프로세스 시작
    assert sp.play('dispatch_notice') is True
    assert procs[0].terminated is True
    assert len(procs) == 2 and procs[1].running is True
    assert procs[1].cmd[-1].endswith('dispatch_notice.wav')

    # 이미 자연 종료된 프로세스는 다시 terminate 하지 않음
    procs[1].running = False
    procs[1].rc = 0
    assert sp.play('med_reminder') is True
    assert procs[1].terminated is False
    assert len(procs) == 3

    # close() 호출 시 실행 중인 재생 종료
    sp.close()
    assert procs[2].terminated is True


def test_log_player_and_aplay_error_warned_once(tmp_path):
    """log 모드는 서브프로세스를 띄우지 않고 로그만 남기며, aplay 실패는 경고를 1회만 남긴다."""
    sounds_dir = _make_sounds(tmp_path)
    infos: list[str] = []
    warns: list[str] = []
    called = []

    sp_log = SpeechPlayer(
        DEFAULT_CLIPS,
        sounds_dir,
        player='log',
        popen_fn=lambda cmd: called.append(cmd),
        info_fn=infos.append,
        warn_fn=warns.append,
    )
    assert sp_log.play('dispatch_notice') is True
    assert called == []
    assert any('재생(log): dispatch_notice' in m for m in infos)

    # aplay 미설치(FileNotFoundError) 모사 → 노드가 죽지 않고 경고는 1회만 출력
    err_warns: list[str] = []

    def broken_popen(cmd: list[str]):
        raise FileNotFoundError('No such file or directory: aplay')

    sp_err = SpeechPlayer(DEFAULT_CLIPS, sounds_dir, player='aplay', popen_fn=broken_popen, warn_fn=err_warns.append)
    assert sp_err.play('med_reminder') is False
    assert sp_err.play('dispatch_notice') is False
    assert len(err_warns) == 1


def test_placeholder_wav_files_format_and_distinct_tones():
    """생성된 sounds/*.wav 자리표시 파일이 22050Hz mono 16bit 약 1초이며 서로 다른 파형인지 확인한다."""
    sounds_dir = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'sounds'))
    frames_by_name = {}
    for fname in ('med_reminder.wav', 'dispatch_notice.wav'):
        path = os.path.join(sounds_dir, fname)
        assert os.path.isfile(path), path
        with wave.open(path, 'rb') as wf:
            assert wf.getnchannels() == 1
            assert wf.getsampwidth() == 2
            assert wf.getframerate() == 22050
            dur = wf.getnframes() / wf.getframerate()
            assert 0.8 <= dur <= 1.2
            frames_by_name[fname] = wf.readframes(wf.getnframes())
    assert frames_by_name['med_reminder.wav'] != frames_by_name['dispatch_notice.wav']

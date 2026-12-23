"""Activity-alarm floor scene. Keep the live view until the operator releases it."""
import os
import select
import subprocess
import sys
import time
from urllib.parse import quote
import webbrowser


def open_watch(url):
    if os.getenv('DEMO_OPEN_VIDEO', '1') == '0':
        return
    try:
        if os.getenv('WSL_DISTRO_NAME'):
            subprocess.run(['explorer.exe', url], timeout=5)
        else:
            webbrowser.open_new_tab(url)
    except (OSError, subprocess.TimeoutExpired, webbrowser.Error):
        print('브라우저 자동 열기 실패 · 위 주소를 직접 열어 주세요.')


def release_requested():
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.readline().strip().lower() in ('해제', 'end')
    return False


def floor_report(eid, events, stream_path, caption, interactive, hold_sec):
    """Return (passed, already_ended). Only automatic rehearsals have a timeout."""
    opened = watching = reported = prompted = False
    last = None
    start = time.monotonic()
    hold_since = None
    passed = False
    while True:
        history = events(eid)
        if any(e['type'] == 'emergency_ended' for e in history):
            caption('관제에서 응급 해제됨')
            return passed, True
        observations = [e for e in history if e['type'] in ('person_found', 'assessment_updated')]
        sid = next((e['detail']['stream_id'] for e in observations
                    if (e.get('detail') or {}).get('stream_id')), None)
        latest = observations[-1] if observations else {}
        evidence = latest.get('evidence') or {}
        state = (evidence.get('posture'), evidence.get('surface'), evidence.get('activity'), latest.get('severity'))
        if observations and state != last:
            caption(f'현장 판정 · 자세={state[0]} 위치={state[1]} 활동={state[2]} 단계={state[3]}')
            last = state
        path = stream_path(sid) if sid else {}
        live = bool(path.get('ready') or path.get('online'))
        if live and not opened:
            url = 'http://localhost:8889/' + quote(sid, safe='') + '/'
            caption('MediaMTX 송출 중 · 실시간 영상 ' + url)
            if interactive:
                open_watch(url)
            opened = True
        if live and path.get('readers') and not watching:
            caption('MediaMTX 시청 연결 확인')
            watching = True
        if not reported and any(e['type'] == 'assessment_updated' and e.get('severity') == 'emergency'
                                for e in observations):
            caption('Mock 관제에서 응급 격상 수신 · ' + eid)
            reported = True
        passed = live and reported and any(
            (e.get('evidence') or {}).get('surface') == 'floor' and e['evidence'].get('posture') == 'lying'
            for e in observations)
        now = time.monotonic()
        if not interactive:
            if not passed:
                hold_since = None
            elif hold_since is None:
                hold_since = now
            elif now - hold_since >= hold_sec:
                return True, False
            if now - start >= 90:
                caption('자동 리허설 시간 초과 · 바닥 누움, 응급 격상 또는 영상 미확인 NG')
                return False, False
        elif passed or now - start >= 45:
            if not prompted:
                if not passed:
                    caption('바닥 누움, 응급 격상 또는 영상 미확인 · 계속 관찰합니다')
                caption('현장 유지 중 · 영상 확인 후 해제 또는 end 입력 + Enter로 HOME 복귀 (Enter만 누르면 유지)')
                prompted = True
            if release_requested():
                return passed, False
        time.sleep(0.5)

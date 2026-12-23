"""Step 6 단위 시험: 사진 촬영 순서(PhotoSession), 사진 업로드(CaptureUploader ↔ Mock 서버), 송출 명령.

    cd ros2_ws/src/tb3_core && python -m pytest -q test
"""
import importlib.util
import json
import math
import os
import sys
import threading
import time
from http.server import ThreadingHTTPServer

import pytest

from tb3_core.captures import CaptureUploader
from tb3_core.outbox import Outbox
from tb3_core.emergency import PhotoConfig, PhotoSession
from tb3_core.streamer import Streamer

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))


def _fr(face=True, conf=0.8):
    return {'jpeg': b'x', 'conf': conf, 'bbox': [10, 20, 300, 200], 'face_ok': face, 'detected': True}


def _run(ps, script, pick_at, t0=0.0, dt=0.2, pose=None, severity='suspected'):
    t, acts = t0, []
    for sec, nav, frame in script:
        for _ in range(int(round(sec / dt))):
            acts += ps.step(t, nav_state=nav, frame=frame, pick_at=pick_at,
                            pose=pose() if callable(pose) else pose, severity=severity)
            t += dt
    return acts, t


def _kinds(acts):
    return [a[1] if a[0] == 'event' else a[0] for a in acts]


def _free(person, theta, dists):
    d = dists[0]
    x, y = person[0] + d * math.cos(theta), person[1] + d * math.sin(theta)
    return x, y, math.atan2(person[1] - y, person[0] - x)


def test_photo_first_face_immediately_then_two_spots():
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0)
    acts, t = _run(ps, [(0.2, 'arrived', _fr())], _free)
    assert _kinds(acts) == ['upload', 'go_to']                 # 얼굴 보이면 바로 올리고 다음 각도로
    g = acts[1]
    assert abs(math.hypot(g[1] - 1.0, g[2]) - 0.7) < 1e-6
    assert abs(math.atan2(g[2], g[1] - 1.0) - math.pi / 2) < 1e-6   # 첫 시점(0°) 기준 +90°
    for _ in range(2):
        a, t = _run(ps, [(1.0, 'moving', None), (0.2, 'arrived', None), (1.2, 'arrived', _fr(face=False))],
                    _free, t0=t)
        acts += a
    k = _kinds(acts)
    assert k.count('upload') == 1 + 2 and k.count('go_to') == 2        # 12/13: 시점 바꾸기 최대 2곳
    cd = [a for a in acts if a[0] == 'event'][-1][2]['detail']
    assert cd == {'total': 3, 'reason': None} and ps.face_photos == 1
    assert ps.phase == 'done'


def test_photo_no_face_uploads_best_and_reports():
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0, cfg=PhotoConfig(extra_max=0))
    acts, _ = _run(ps, [(1.0, 'arrived', _fr(face=False, conf=0.6)), (1.0, 'arrived', _fr(face=False, conf=0.9)),
                        (5.0, 'arrived', _fr(face=False, conf=0.7))], _free)
    ups = [a for a in acts if a[0] == 'upload']
    assert len(ups) == 1 and ups[0][1]['conf'] == 0.9          # 얼굴 없으면 기다린 끝에 최고 신뢰도 한 장
    assert acts[-2][2]['detail']['reason'] == 'face_not_visible'


def test_photo_blocked_angles_and_close_fallback():
    def pick(person, theta, dists):
        if abs(math.sin(theta)) > 0.1:                          # ±90°(±30° 비켜도) 는 0.7·0.5 모두 막힘
            return None
        return _free(person, theta, (dists[-1],))               # 180° 는 근접 0.5
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0, cfg=PhotoConfig(extra_max=3))
    acts, t = _run(ps, [(0.2, 'arrived', _fr())], pick)
    assert _kinds(acts) == ['upload', 'go_to']
    assert abs(math.hypot(acts[1][1] - 1.0, acts[1][2]) - 0.5) < 1e-6
    a, _ = _run(ps, [(0.2, 'arrived', None), (1.2, 'arrived', _fr())], pick, t0=t)
    cd = [x for x in a if x[0] == 'event'][-1][2]['detail']
    assert cd['total'] == 2 and cd['reason'] == 'some_angles_unsafe'
    assert set(cd) == {'total', 'reason'} and ps.skipped == ['+90deg_blocked', '-90deg_blocked']


def test_photo_time_limit_and_abort():
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0, cfg=PhotoConfig(total_sec=3.0))
    acts, _ = _run(ps, [(0.2, 'arrived', _fr())], _free)
    acts2, _ = _run(ps, [(4.0, 'moving', None)], _free, t0=0.2)
    assert _kinds(acts2)[-2:] == ['capture_done', 'done']
    assert acts2[-2][2]['detail']['reason'] == 'time_limit' and acts2[-2][2]['detail']['total'] == 1
    ps2 = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0)
    a = ps2.abort('emergency_ended')
    assert a[0][2]['detail']['reason'] == 'emergency_ended' and ps2.abort('x') == []


def test_photo_emergency_with_face_does_not_move():
    # 이미 emergency 이고 얼굴 사진이 있으면 시점을 바꿀 이유가 없음 (12/13)
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0)
    acts, _ = _run(ps, [(0.2, 'arrived', _fr())], _free, pose=(1.7, 0.0, math.pi), severity='emergency')
    assert _kinds(acts) == ['upload', 'capture_done', 'done']


def test_photo_returns_to_best_view():
    # 첫 자리: 얼굴 X conf 0.7 / 둘째 자리: 얼굴 O conf 0.6 / 셋째 자리: 얼굴 X conf 0.95
    # → 얼굴 보인 자리 우선 → 둘째 자리로 복귀
    pos = {'p': (1.7, 0.0, math.pi)}
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0)
    acts, t = _run(ps, [(7.0, 'arrived', _fr(face=False, conf=0.7))], _free, pose=lambda: pos['p'])
    g1 = [a for a in acts if a[0] == 'go_to'][-1]
    pos['p'] = (g1[1], g1[2], g1[3])
    a, t = _run(ps, [(0.2, 'arrived', None), (1.2, 'arrived', _fr(face=True, conf=0.6))], _free, t0=t,
                pose=lambda: pos['p'])
    g2 = [x for x in a if x[0] == 'go_to'][-1]
    second = pos['p']
    pos['p'] = (g2[1], g2[2], g2[3])
    a, t = _run(ps, [(0.2, 'arrived', None), (1.2, 'arrived', _fr(face=False, conf=0.95))], _free, t0=t,
                pose=lambda: pos['p'])
    k = _kinds(a)
    i = k.index('capture_done')
    assert k[i + 1] == 'go_to' and a[i + 1][1:] == second        # 촬영 끝 → 얼굴 보인 둘째 자리로 복귀
    assert k[-1] == 'done' and ps.phase == 'done'                # (스크립트가 계속 '도착'이라 바로 복귀 완료)
    assert ps.abort('emergency_ended') == []                   # capture_done 은 이미 보냄


def test_flow_upgrade_after_still_floor_lying():
    from tb3_core.emergency import EmergencyFlow
    seen = {'detected': True, 'confidence': 0.8, 'posture': 'lying', 'activity': 'stationary', 'frame_conf': 0.8}
    fl = EmergencyFlow((1.8, -0.5), known_person=True)
    fl.step(0.0, nav_state='idle', obs=seen, pose=(1.2, -0.2, 0), pick=None, ground=('floor', (1.8, -0.5)))
    t, ups = 0.2, []
    for i in range(80):                                           # 16초: 5초째 한 tick 끊김 (1초 미만 → 누적 유지, 12/14)
        ok = i != 25
        ups += [a for a in fl.step(t, nav_state='idle', obs=seen, pose=(1.2, -0.2, 0), pick=None,
                                   ground=('floor', (1.8, -0.5)), still_floor_lying=ok) if a[0] == 'upgrade']
        if ups and not hasattr(fl, '_t_up'):
            fl._t_up = t
        t += 0.2
    assert len(ups) == 1 and ups[0][1]['posture'] == 'lying'
    assert fl._t_up <= 0.2 + 10.0 + 0.5                           # 짧은 끊김은 처음부터 다시 세지 않음


def test_streamer_cmd_formats():
    st = Streamer(ffmpeg='ffmpeg', rtsp_base='rtsp://127.0.0.1:8554/')
    st.stream_id = 'evt-20261212-0001'
    c = st.cmd('mjpeg')
    assert c[-1] == 'rtsp://127.0.0.1:8554/evt-20261212-0001' and ['-f', 'mjpeg'] == c[c.index('-i') - 2:c.index('-i')]
    c = st.cmd('rgb24', 640, 480)
    assert '640x480' in c and 'rgb24' in c and 'libx264' in c
    assert Streamer(ffmpeg='/no/such/ffmpeg').start('x') is False


# ---------------------------------------------------------------- 업로드 ↔ Mock 서버
@pytest.fixture(scope='module')
def mock():
    spec = importlib.util.spec_from_file_location('mock_server', os.path.join(ROOT, 'mock_server', 'mock_server.py'))
    m = importlib.util.module_from_spec(spec)
    sys.modules['mock_server'] = m
    spec.loader.exec_module(m)
    m.ARGS = type('A', (), {'token': 'dev-token', 'delay': 0.0, 'log': None, 'capture_dir': None, 'quiet': 0})()
    m.log = lambda msg: None
    srv = ThreadingHTTPServer(('127.0.0.1', 0), m.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield m, f'http://127.0.0.1:{srv.server_address[1]}'
    srv.shutdown()


def _jpeg(w=640, h=480):
    cv2 = pytest.importorskip('cv2')
    np = pytest.importorskip('numpy')
    return cv2.imencode('.jpg', np.zeros((h, w, 3), np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


def _meta(eid, seq=1, cid=None):
    return {'event_id': eid, 'capture_id': cid or f'00000000-0000-0000-0000-{seq:012d}', 'robot_id': 'tb3-01',
            'ts': '2026-12-12T10:00:00.000+09:00', 'seq': seq, 'total': None,
            'pose': {'x': 1.0, 'y': 0.0, 'yaw': 0.0}, 'room': 'living',
            'detection': {'detected': True, 'confidence': 0.8, 'bbox': [1, 2, 3, 4]}}


def _wait(cond, sec=5.0):
    t = time.monotonic()
    while time.monotonic() - t < sec:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_upload_waits_for_ack_then_posts(mock, tmp_path):
    m, base = mock
    acked = set()
    box = Outbox(':memory:')
    eid = 'evt-20261212-0101'
    box.put('event', f'{eid}-01', '{}')                         # emergency_started 가 아직 큐에 (ACK 전)
    up = CaptureUploader(base + '/api/robot/captures', 'dev-token', acked.__contains__, box)
    up.enqueue(_meta(eid), _jpeg(), f'{eid}-01')
    time.sleep(0.6)
    assert up.stats['attempts'] == 0                           # emergency_started ACK 전에는 안 올림
    m.handle_event({'event_id': eid, 'message_id': f'{eid}-01', 'type': 'emergency_started',
                    'source': 'simulation', 'severity': 'suspected', 'room': None, 'target': None})
    acked.add(f'{eid}-01')
    assert _wait(lambda: up.stats['uploaded'] == 1)
    rec = m.S.capture_log[-1]
    assert rec['event_id'] == eid and rec['size'] == [640, 480] and rec['seq'] == 1
    up.close()


def test_upload_422_then_keep_local_and_400_drop(mock, tmp_path):
    m, base = mock
    box = Outbox(str(tmp_path / 'outbox.db'))
    up = CaptureUploader(base + '/api/robot/captures', 'dev-token', lambda mid: True, box, retry_window_sec=1.5)
    cid = '11111111-0000-0000-0000-000000000001'
    up.enqueue(_meta('evt-20261212-0999', cid=cid), _jpeg(), None)
    assert _wait(lambda: up.stats['kept'] == 1, 8.0)           # 모르는 event_id → 422 재시도 → 로컬 큐 보관
    assert box.is_pending(cid) and json.loads(box.peek('capture', now=1e12).body)['event_id'] == 'evt-20261212-0999'
    up.enqueue(_meta('evt-20261212-0101', seq=2), _jpeg(320, 240), None)   # 크기 위반 → 400, 재시도 안 함
    assert _wait(lambda: up.stats['dropped'] == 1)
    up.close()


def test_photo_holds_before_moving_when_suspected():
    cfg = PhotoConfig(hold_sec=13.0)
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0, cfg=cfg)
    acts, t = _run(ps, [(0.2, 'arrived', _fr()), (5.0, 'arrived', None)], _free)
    assert _kinds(acts) == ['upload'] and ps.phase == 'holding'            # 첫 사진은 바로, 이동은 보류
    acts, t = _run(ps, [(2.0, 'arrived', None)], _free, t0=t, severity='emergency')
    assert _kinds(acts) == ['capture_done', 'done']                       # 격상 + 얼굴 사진 → 안 움직이고 끝
    assert acts[0][2] == {'detail': {'total': 1, 'reason': None}}


def test_photo_hold_expires_then_moves():
    ps = PhotoSession((1.0, 0.0), (1.7, 0.0), 0.0, cfg=PhotoConfig(hold_sec=3.0))
    acts, t = _run(ps, [(0.2, 'arrived', _fr()), (4.0, 'arrived', None)], _free)
    assert _kinds(acts) == ['upload', 'go_to']                             # 보류가 끝나도 suspected → 시점 바꾸기

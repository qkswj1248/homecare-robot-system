"""heartbeat HTTP 전송 스레드.

왜 스레드인가: requests.post 는 응답이 올 때까지 멈춘다(블로킹). ROS 콜백 안에서 직접 부르면
서버가 느리거나 꺼졌을 때 timeout 동안 순찰·TF·액션 콜백이 모두 멈춘다. 그래서
  ROS 쪽(타이머)  → submit(body) → [보낼 것 1칸] → 전송 스레드 → POST
  ROS 쪽(타이머)  ← poll()        ← [받은 응답 큐] ←
로 나누고, ROS 쪽은 절대 기다리지 않는다.

heartbeat 는 '재전송 안 함': 이전 것이 아직 전송 중인데 새 것이 오면 오래된 것을 버리고 새 것만 보낸다.
"""
import queue
import threading
import time

import requests


class HeartbeatSender:
    def __init__(self, url, token, timeout_sec=1.0, logger=None):
        self.url = url
        self.timeout_sec = timeout_sec
        self.log = logger or (lambda level, msg: None)
        self._session = requests.Session()
        self._session.headers.update({'Authorization': f'Bearer {token}',
                                      'Content-Type': 'application/json'})
        self._outbox = queue.Queue(maxsize=1)
        self._inbox = queue.Queue()
        self._stop = threading.Event()
        self.stats = {'sent': 0, 'ok': 0, 'fail': 0, 'dropped': 0, 'last_ok_mono': None,
                      'last_error': None}
        self._thread = threading.Thread(target=self._run, name='heartbeat-sender', daemon=True)
        self._thread.start()

    def submit(self, body):
        """보낼 heartbeat 를 맡긴다. 앞의 것이 아직 안 나갔으면 버리고 바꿔 넣는다."""
        try:
            self._outbox.get_nowait()
            self.stats['dropped'] += 1
        except queue.Empty:
            pass
        self._outbox.put_nowait(body)

    def poll(self):
        """받은 응답들 [(seq, status_code, json_or_None)] (ROS 타이머에서 호출)."""
        out = []
        while True:
            try:
                out.append(self._inbox.get_nowait())
            except queue.Empty:
                return out

    def connected(self, within_sec=5.0):
        t = self.stats['last_ok_mono']
        return t is not None and time.monotonic() - t < within_sec

    def close(self):
        self._stop.set()

    def _run(self):
        while not self._stop.is_set():
            try:
                body = self._outbox.get(timeout=0.2)
            except queue.Empty:
                continue
            self.stats['sent'] += 1
            try:
                r = self._session.post(self.url, json=body, timeout=self.timeout_sec)
                data = None
                try:
                    data = r.json()
                except ValueError:
                    pass
                if r.status_code == 200:
                    self.stats['ok'] += 1
                    self.stats['last_ok_mono'] = time.monotonic()
                    if self.stats['last_error']:
                        self.log('info', f'서버 연결 복구 (seq {body["seq"]})')
                        self.stats['last_error'] = None
                else:
                    self._fail(f'HTTP {r.status_code}', body)
                self._inbox.put((body['seq'], r.status_code, data))
            except requests.RequestException as e:
                self._fail(type(e).__name__, body)

    def _fail(self, err, body):
        self.stats['fail'] += 1
        if err != self.stats['last_error']:          # 같은 오류를 1초마다 찍지 않게, 바뀔 때만
            self.log('warn', f'heartbeat 전송 실패: {err} (seq {body["seq"]}) — 재전송 없이 다음 주기에 새 값')
        self.stats['last_error'] = err

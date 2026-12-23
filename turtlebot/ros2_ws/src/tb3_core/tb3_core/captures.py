"""사진 업로드 스레드 (Step 6·7). POST /api/robot/captures (multipart: meta JSON 문자열 + image JPEG).

규칙 (ref/02 장애 처리):
  - emergency_started 가 ACK 된 뒤에만 올린다 (사진이 이벤트보다 먼저 도착하지 않게). ACK 를 기다리는 동안 사진은 큐에 남음
  - 422 = 서버가 event_id 를 아직 모름 → 약 30초 동안 backoff 재시도 후 로컬 보관
  - timeout·429·5xx → backoff 재시도 (최대 약 30초) 후 로컬 보관
  - 400·401·403·409 → 재시도 없이 로그
  - 로컬 보관 (Step 7) = SQLite 큐(Outbox)에 남겨 두고 kept_retry_sec 마다 한 번씩 다시 시도.
    이벤트 전송이 다시 성공하면(서버 복구) 바로 깨워서 보낸다. 프로세스를 다시 켜도 남는다.
    보관된 사진은 큐 맨 앞을 막지 않는다 (next_try 로 뒤로 미룸) → 새 사진이 먼저 올라감
"""
import json
import threading
import time

import requests

DROP_CODES = {400, 401, 403, 409}


class CaptureUploader:
    def __init__(self, url, token, is_acked, outbox, timeout_sec=5.0, logger=None, retry_window_sec=30.0,
                 kept_retry_sec=30.0, clock=time.time):
        self.url = url
        self.timeout_sec = timeout_sec
        self.is_acked = is_acked              # is_acked(message_id) → bool (EventSender.is_acked)
        self.box = outbox
        self.log = logger or (lambda level, msg: None)
        self.retry_window_sec = retry_window_sec
        self.kept_retry_sec = kept_retry_sec
        self.clock = clock
        self._session = requests.Session()
        self._session.headers.update({'Authorization': f'Bearer {token}'})
        self._wake_ev = threading.Event()
        self._stop = threading.Event()
        self.stats = {'queued': 0, 'uploaded': 0, 'kept': 0, 'dropped': 0, 'attempts': 0,
                      'resent_from_disk': outbox.count('capture')}
        self.results = {}                     # capture_id → 'uploaded' / 'kept' / 'dropped'
        self._first_try = {}                  # capture_id → 이번 프로세스에서 처음 시도한 시각
        self._thread = threading.Thread(target=self._run, name='capture-uploader', daemon=True)
        self._thread.start()

    def enqueue(self, meta, jpeg, gate_message_id):
        """gate_message_id: 이 사진보다 먼저 ACK 돼야 하는 이벤트 (emergency_started 의 message_id)."""
        self.stats['queued'] += 1
        self.box.put('capture', meta['capture_id'], json.dumps(meta, ensure_ascii=False), jpeg, gate_message_id)
        self._wake_ev.set()

    def wake(self):
        """서버가 다시 응답함 → 보관 중인 사진을 바로 다시 시도."""
        self.box.wake('capture')
        self._wake_ev.set()

    def pending(self):
        return self.box.count('capture')

    def close(self):
        self._stop.set()
        self._wake_ev.set()
        self._thread.join(timeout=3.0)

    def _post(self, meta, jpeg):
        self.stats['attempts'] += 1
        files = {'meta': (None, json.dumps(meta, ensure_ascii=False), 'application/json'),
                 'image': (f'{meta["capture_id"]}.jpg', jpeg, 'image/jpeg')}
        try:
            r = self._session.post(self.url, files=files, timeout=self.timeout_sec)
        except requests.RequestException as e:
            return 'retry', type(e).__name__
        if r.status_code in (200, 201):
            return 'ok', str(r.status_code)
        if r.status_code in DROP_CODES:
            return 'drop', f'HTTP {r.status_code} {r.text[:120]}'
        return 'retry', f'HTTP {r.status_code}'          # 422·429·5xx 등

    def _gate_open(self, gate):
        # ACK 됐거나, 큐에 없는(거절·만료·모르는) 이벤트면 더 기다려도 소용없음 → 보낸다 (서버가 422 로 답하면 보관)
        return not gate or self.is_acked(gate) or not self.box.is_pending(gate)

    def _run(self):
        wait = {}
        while not self._stop.is_set():
            row = self.box.peek('capture')
            if row is None or not self._gate_open(row.gate):
                self._wake_ev.wait(0.2 if row is not None else 0.5)
                self._wake_ev.clear()
                continue
            meta, cid = json.loads(row.body), row.key
            now = self.clock()
            t0 = self._first_try.setdefault(cid, now)
            res, why = self._post(meta, row.blob)
            if res == 'ok':
                self.box.remove(cid, 'acked')
                self.stats['uploaded'] += 1
                self.results[cid] = 'uploaded'
                self.log('info', f'사진 업로드 seq={meta["seq"]} {cid[:8]} ({len(row.blob) // 1024}KB)'
                         + (f' {row.tries + 1}회째' if row.tries else ''))
                continue
            if res == 'drop':
                self.box.remove(cid, 'dropped')
                self.stats['dropped'] += 1
                self.results[cid] = 'dropped'
                self.log('warn', f'사진 {cid[:8]} 거절, 재시도 안 함: {why}')
                continue
            if now - t0 >= self.retry_window_sec:
                # 로컬 보관: 큐에 남기고 kept_retry_sec 뒤에 다시 (그동안 다른 사진이 먼저)
                self.box.tried(cid, next_try=now + self.kept_retry_sec)
                if self.results.get(cid) != 'kept':
                    self.stats['kept'] += 1
                    self.results[cid] = 'kept'
                    self.log('warn', f'사진 {cid[:8]} 업로드 실패({why}) → 로컬 큐 보관, '
                             f'{self.kept_retry_sec:.0f}초마다·서버 복구 시 다시 [사진 큐 {self.pending()}]')
                continue
            w = wait.get(cid, 1.0)
            wait[cid] = min(w * 2, 8.0)
            self.box.tried(cid)
            self.log('warn', f'사진 {cid[:8]} 업로드 실패({why}) → {w:.0f}초 뒤 재시도')
            self._stop.wait(w)

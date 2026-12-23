"""응급 이벤트: event_id 발급, 이벤트 JSON 만들기, 전송 스레드. ROS 와 무관한 순수 파이썬.

기준: ref/02 인터페이스 정의표 'POST /api/robot/events'

    ids = EventIdGen('~/.tb3/event_ids.json')
    inc = Incident(ids.new())                    # evt-20261212-0001
    body = inc.event('emergency_started', source='simulation', ..., robot_id=..., tz=...)
    sender = EventSender(url, token, Outbox('~/.tb3/outbox.db'))
    sender.enqueue(body)                          # 기다리지 않음. SQLite 에 넣고 순서대로 보냄

event_id 는 로봇이 발급한다 (evt-YYYYMMDD-NNNN). 프로세스를 다시 켜도 같은 번호를 또 쓰면 서버가
'같은 ID 에 다른 내용'(409)으로 거절하므로, 날짜별 마지막 번호를 파일에 남겨 이어서 센다.
message_id = {event_id}-{nn}, 사고 안에서 01 부터. 같은 message_id 재전송은 서버가 중복 저장하지 않는다.

전송 규칙 (공통 규칙 표)
  - 200·201: ACK → 큐에서 지우고 다음 이벤트
  - timeout·연결 실패·422·429·5xx: 일시 실패 → 즉시 3회 재시도 후 backoff(1→2→4…최대 10초)로 계속
    (큐는 SQLite 라 그동안 프로세스가 죽어도 남고, 다시 켜면 남은 것부터 순서대로 보낸다)
  - 400·401·403·409: 재시도해도 같은 결과 → 기록하고 버림(운영자 확인)
  - 순서 보장: 앞 이벤트가 ACK 될 때까지 뒤 이벤트는 기다린다 (타임라인 순번)
  - 시작이 안 된 사고의 이벤트는 버린다 (12/15, interface_memo I절): emergency_started 가 거절(400 등)되면
    같은 event_id 의 뒤 이벤트를 보내지 않고 버린다. 서버는 사고가 없으니 422 만 돌려주고, 순서 보장 때문에
    그 뒤의 다른 사고 이벤트까지 영영 막히기 때문. 재시작으로 거절 기록을 잃은 경우를 위해 같은 이벤트가
    422 를 unknown_event_limit_sec(60초) 넘게 받아도 버린다.
  - 같은 message_id 재전송은 서버가 중복 저장하지 않는다 (ACK 응답이 오는 길에 끊기면 같은 이벤트를 또 보냄)
"""
import json
import os
import threading
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import requests

EVENT_TYPES = ('emergency_started', 'arrived', 'nav_failed', 'person_found', 'person_not_found',
               'assessment_updated', 'capture_done', 'emergency_ended')
SOURCES = ('robot_camera', 'mmwave', 'watch', 'manual', 'simulation', 'activity_alarm')   # activity_alarm: 활동 미감지 출동 (interface G절)
SEVERITIES = ('suspected', 'emergency', 'unknown')
ABNORMAL_TYPES = ('fall_suspected', 'abnormal_posture', 'unresponsive', 'help_requested', 'unknown')

RETRY_CODES = {422, 429}            # + 5xx
DROP_CODES = {400, 401, 403, 409}


class EventIdGen:
    def __init__(self, state_path, tz='Asia/Seoul'):
        self.path = os.path.expanduser(state_path)
        self.tz = ZoneInfo(tz)

    def _load(self):
        try:
            with open(self.path, encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def new(self):
        today = datetime.now(self.tz).strftime('%Y%m%d')
        st = self._load()
        n = st.get('n', 0) + 1 if st.get('date') == today else 1
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        tmp = self.path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump({'date': today, 'n': n}, f)
        os.replace(tmp, self.path)          # 쓰다 꺼져도 파일이 깨지지 않게 (원자적 교체)
        return f'evt-{today}-{n:04d}'


class Incident:
    """사고 한 건. message_id 순번을 센다."""

    def __init__(self, event_id, source, robot_id, map_id, tz='Asia/Seoul'):
        self.event_id = event_id
        self.source = source
        self.robot_id = robot_id
        self.map_id = map_id
        self.tz = ZoneInfo(tz)
        self.nn = 0

    def event(self, type_, *, severity, abnormal_type, mode, pose, room, target=None, evidence=None,
              detail=None):
        if type_ not in EVENT_TYPES:
            raise ValueError(f'type={type_}')
        if severity not in SEVERITIES or abnormal_type not in ABNORMAL_TYPES:
            raise ValueError(f'severity={severity} abnormal_type={abnormal_type}')
        if type_ == 'emergency_started' and evidence is None and self.source not in ('mmwave', 'simulation', 'activity_alarm'):
            raise ValueError('경로 B(robot_camera) emergency_started 는 evidence 필수')
        self.nn += 1
        return {
            'event_id': self.event_id,
            'message_id': f'{self.event_id}-{self.nn:02d}',
            'robot_id': self.robot_id,
            'ts': datetime.now(self.tz).isoformat(timespec='milliseconds'),
            'type': type_,
            'source': self.source,
            'severity': severity,
            'abnormal_type': abnormal_type,
            'mode': mode,
            'map_id': self.map_id,
            'pose': None if pose is None else
            {'x': round(pose[0], 3), 'y': round(pose[1], 3), 'yaw': round(pose[2], 3)},
            'room': room if pose is not None else None,
            'target': None if target is None else {'x': round(target[0], 3), 'y': round(target[1], 3)},
            'evidence': evidence,
            'detail': detail,
        }


class EventSender:
    def __init__(self, url, token, outbox, timeout_sec=2.0, logger=None, on_ack=None,
                 immediate_retries=3, backoff_max=10.0, on_link=None, unknown_event_limit_sec=60.0):
        self.url = url
        self.box = outbox
        self.on_link = on_link                # on_link() — 실패하던 전송이 다시 성공함 (사진 큐 깨우기용)
        self.timeout_sec = timeout_sec
        self.log = logger or (lambda level, msg: None)
        self.on_ack = on_ack                  # on_ack(body) — 전송 스레드에서 불림. 가벼운 일만
        self.immediate_retries = immediate_retries
        self.backoff_max = backoff_max
        self.unknown_event_limit_sec = unknown_event_limit_sec
        self.dead_events = set()              # 시작 이벤트가 거절된 event_id → 뒤 이벤트는 버림
        self._session = requests.Session()
        self._session.headers.update({'Authorization': f'Bearer {token}', 'Content-Type': 'application/json'})
        self._wake = threading.Event()
        self._stop = threading.Event()
        self.acked = set()                    # 이번 프로세스에서 ACK 받은 message_id (재시작 전 것은 box.done)
        self.stats = {'queued': 0, 'acked': 0, 'dropped': 0, 'attempts': 0, 'resent_from_disk': outbox.count('event')}
        self.link_ok = True
        self._thread = threading.Thread(target=self._run, name='event-sender', daemon=True)
        self._thread.start()

    def enqueue(self, body):
        self.stats['queued'] += 1
        self.box.put('event', body['message_id'], json.dumps(body, ensure_ascii=False))
        self._wake.set()

    def is_acked(self, message_id):
        return message_id in self.acked or self.box.done_status(message_id) == 'acked'

    def pending(self):
        return self.box.count('event')

    def close(self):
        self._stop.set()
        self._wake.set()
        self._thread.join(timeout=3.0)

    def _post(self, body):
        """→ 'ok' / 'retry' / 'drop', 설명"""
        self.stats['attempts'] += 1
        try:
            r = self._session.post(self.url, json=body, timeout=self.timeout_sec)
        except requests.RequestException as e:
            return 'retry', type(e).__name__
        if r.status_code in (200, 201):
            return 'ok', str(r.status_code)
        if r.status_code in DROP_CODES:
            return 'drop', f'HTTP {r.status_code} {r.text[:120]}'
        if r.status_code in RETRY_CODES or r.status_code >= 500:
            return 'retry', f'HTTP {r.status_code}'
        return 'drop', f'HTTP {r.status_code}'

    def _run(self):
        tries, wait, first_422 = 0, 1.0, None
        cur = None
        while not self._stop.is_set():
            row = self.box.peek('event')
            if row is None:
                self._wake.wait(0.5)
                self._wake.clear()
                continue
            if row.key != cur:
                cur, tries, wait, first_422 = row.key, 0, 1.0, None
            body = json.loads(row.body)
            if body.get('event_id') and body.get('event_id') in self.dead_events:
                self.box.remove(row.key, 'dropped')
                self.stats['dropped'] += 1
                self.log('warn', f'이벤트 {row.key} 버림: 사고 시작({body.get("event_id")})이 서버에 없음')
                continue
            res, why = self._post(body)
            tries += 1
            self.box.tried(row.key)
            if res == 'ok':
                self.box.remove(row.key, 'acked')
                self.acked.add(row.key)
                self.stats['acked'] += 1
                self.log('info', f'이벤트 ACK {body["type"]} {row.key}' + (f' ({tries}회째)' if tries > 1 else '')
                         + (f' [큐 남음 {self.pending()}]' if not self.link_ok else ''))
                if not self.link_ok:
                    self.link_ok = True
                    self.log('info', '이벤트 서버 다시 응답 → 큐에 남은 것 순서대로 전송')
                    if self.on_link:
                        self.on_link()
                if self.on_ack:
                    try:
                        self.on_ack(body)
                    except Exception as e:  # noqa: BLE001
                        self.log('warn', f'on_ack 오류: {e}')
                continue
            if res == 'retry' and why.startswith('HTTP 422'):
                now = time.monotonic()
                first_422 = first_422 if first_422 is not None else now
                if now - first_422 > self.unknown_event_limit_sec:
                    res, why = 'drop', f'{why} {self.unknown_event_limit_sec:.0f}초 넘게 계속 (사고가 서버에 없음)'
            if res == 'drop':
                self.box.remove(row.key, 'dropped')
                self.stats['dropped'] += 1
                self.log('warn', f'이벤트 {row.key} 거절, 재시도 안 함: {why}')
                if body.get('event_id') and (body.get('type') == 'emergency_started' or why.startswith('HTTP 422')):
                    self.dead_events.add(body['event_id'])
                continue
            if tries <= self.immediate_retries:
                self._stop.wait(0.3)
                continue
            if self.link_ok:
                self.link_ok = False
            self.log('warn', f'이벤트 {row.key} 전송 실패({why}) → {wait:.0f}초 뒤 재시도 [큐 {self.pending()}]')
            self._stop.wait(wait)
            wait = min(wait * 2, self.backoff_max)

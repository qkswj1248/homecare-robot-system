"""로컬 영속 재전송 큐 (Step 7). SQLite 파일 하나에 events·captures 를 담는다. ROS 와 무관한 순수 파이썬.

    box = Outbox('~/.tb3/outbox.db')
    box.put('event', message_id, body_json)                    # 같은 key 는 한 번만 (INSERT OR IGNORE)
    row = box.peek('event')                                     # 가장 먼저 넣은 것 (id 순)
    box.remove(row.key, status='acked')                         # 서버 ACK → 지우고 done 에 기록

왜 SQLite 인가
  - 프로세스가 죽거나 노트북이 재부팅돼도 ACK 안 된 이벤트·사진이 남는다 (메모리 큐는 사라짐)
  - 한 줄 INSERT/DELETE 가 트랜잭션이라 쓰다 꺼져도 파일이 반쯤 깨지지 않는다
  - 표준 라이브러리(sqlite3)라 설치할 것이 없다

state 표: 큐가 아닌 '재시작해도 남아야 하는 상태' (진행 중인 응급). set_state / get_state / del_state.

done 표: ACK(또는 거절)된 key 를 기억한다. 사진은 'emergency_started 가 ACK 된 뒤' 올려야 하는데,
재시작 뒤에는 메모리의 ACK 목록이 비어 있으므로 이 표로 확인한다.
"""
import json
import os
import sqlite3
import threading
import time
from dataclasses import dataclass

SCHEMA = """
CREATE TABLE IF NOT EXISTS items (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    kind TEXT NOT NULL,            -- event / capture
    key TEXT NOT NULL UNIQUE,      -- event: message_id, capture: capture_id
    gate TEXT,                     -- 먼저 ACK 돼야 하는 key (사진 → emergency_started message_id)
    body TEXT NOT NULL,            -- JSON (event 본문 / capture meta)
    blob BLOB,                     -- capture JPEG
    created REAL NOT NULL,         -- 넣은 시각 (epoch 초)
    tries INTEGER NOT NULL DEFAULT 0,
    next_try REAL NOT NULL DEFAULT 0   -- 이 시각 전에는 꺼내지 않음 (보관된 사진의 느린 재시도)
);
CREATE INDEX IF NOT EXISTS items_kind ON items(kind, next_try, id);
CREATE TABLE IF NOT EXISTS done (
    key TEXT PRIMARY KEY,
    status TEXT NOT NULL,          -- acked / dropped / expired
    at REAL NOT NULL
);
CREATE TABLE IF NOT EXISTS state (
    key TEXT PRIMARY KEY,          -- 'incident': 진행 중인 응급 (12/13 결정 10번, 재시작 뒤 이어 가기)
    body TEXT NOT NULL,            -- JSON
    at REAL NOT NULL               -- 마지막으로 쓴 시각 (epoch 초)
);
"""


@dataclass
class Row:
    id: int
    kind: str
    key: str
    gate: str
    body: str
    blob: bytes
    created: float
    tries: int


class Outbox:
    def __init__(self, path, max_age_sec=24 * 3600.0, done_keep_sec=7 * 24 * 3600.0, clock=time.time):
        self.path = os.path.expanduser(path)
        self.max_age_sec = max_age_sec
        self.done_keep_sec = done_keep_sec
        self.clock = clock
        if self.path != ':memory:':
            os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        # 전송 스레드 둘(이벤트·사진)과 노드 스레드가 같이 쓴다 → 연결 하나 + 잠금
        self._db = sqlite3.connect(self.path, check_same_thread=False, isolation_level=None)
        self._lock = threading.Lock()
        with self._lock:
            self._db.execute('PRAGMA journal_mode=WAL')     # 읽기·쓰기 동시, 꺼져도 안전
            self._db.execute('PRAGMA synchronous=NORMAL')
            self._db.executescript(SCHEMA)
        self.expired = self.prune()

    def put(self, kind, key, body, blob=None, gate=None):
        """새로 넣었으면 True, 이미 있던 key 면 False."""
        with self._lock:
            cur = self._db.execute(
                'INSERT OR IGNORE INTO items(kind, key, gate, body, blob, created) VALUES (?,?,?,?,?,?)',
                (kind, key, gate, body, blob, self.clock()))
            return cur.rowcount == 1

    def peek(self, kind, now=None):
        """next_try 가 지난 것 중 가장 먼저 넣은 것. 없으면 None."""
        now = self.clock() if now is None else now
        with self._lock:
            r = self._db.execute(
                'SELECT id, kind, key, gate, body, blob, created, tries FROM items '
                'WHERE kind=? AND next_try<=? ORDER BY id LIMIT 1', (kind, now)).fetchone()
        return Row(*r) if r else None

    def next_due(self, kind):
        """다음에 꺼낼 수 있는 시각 (항목이 없으면 None)."""
        with self._lock:
            r = self._db.execute('SELECT MIN(next_try) FROM items WHERE kind=?', (kind,)).fetchone()
        return r[0]

    def tried(self, key, next_try=0.0):
        with self._lock:
            self._db.execute('UPDATE items SET tries=tries+1, next_try=? WHERE key=?', (next_try, key))

    def wake(self, kind):
        """느린 재시도로 미뤄 둔 항목을 바로 꺼낼 수 있게 (서버가 다시 응답하기 시작했을 때)."""
        with self._lock:
            self._db.execute('UPDATE items SET next_try=0 WHERE kind=?', (kind,))

    def remove(self, key, status='acked'):
        with self._lock:
            self._db.execute('DELETE FROM items WHERE key=?', (key,))
            self._db.execute('INSERT OR REPLACE INTO done(key, status, at) VALUES (?,?,?)',
                             (key, status, self.clock()))

    def done_status(self, key):
        """acked / dropped / expired, 기록 없으면 None."""
        with self._lock:
            r = self._db.execute('SELECT status FROM done WHERE key=?', (key,)).fetchone()
        return r[0] if r else None

    def is_pending(self, key):
        with self._lock:
            return self._db.execute('SELECT 1 FROM items WHERE key=?', (key,)).fetchone() is not None

    def count(self, kind=None):
        with self._lock:
            if kind is None:
                return self._db.execute('SELECT COUNT(*) FROM items').fetchone()[0]
            return self._db.execute('SELECT COUNT(*) FROM items WHERE kind=?', (kind,)).fetchone()[0]

    def keys(self, kind):
        with self._lock:
            return [r[0] for r in self._db.execute('SELECT key FROM items WHERE kind=? ORDER BY id', (kind,))]

    def prune(self):
        """max_age_sec 넘게 못 보낸 항목은 포기(expired), 오래된 done 기록은 지운다. 지운 항목 key 목록."""
        now = self.clock()
        with self._lock:
            old = [r[0] for r in self._db.execute('SELECT key FROM items WHERE created<?',
                                                  (now - self.max_age_sec,))]
            for k in old:
                self._db.execute('DELETE FROM items WHERE key=?', (k,))
                self._db.execute('INSERT OR REPLACE INTO done(key, status, at) VALUES (?,?,?)', (k, 'expired', now))
            self._db.execute('DELETE FROM done WHERE at<?', (now - self.done_keep_sec,))
        return old

    def set_state(self, key, body):
        with self._lock:
            self._db.execute('INSERT OR REPLACE INTO state(key, body, at) VALUES (?,?,?)',
                             (key, json.dumps(body, ensure_ascii=False), self.clock()))

    def get_state(self, key):
        """(dict, 쓴 시각) 또는 None."""
        with self._lock:
            r = self._db.execute('SELECT body, at FROM state WHERE key=?', (key,)).fetchone()
        return (json.loads(r[0]), r[1]) if r else None

    def del_state(self, key):
        with self._lock:
            self._db.execute('DELETE FROM state WHERE key=?', (key,))

    def close(self):
        with self._lock:
            self._db.close()

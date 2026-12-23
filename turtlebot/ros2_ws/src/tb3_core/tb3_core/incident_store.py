"""진행 중인 응급을 재시작해도 이어 가기 위한 저장·복구 (12/13 설계 결정 10번, ROS 무관).

    store = IncidentStore(outbox, max_resume_sec=3600)
    store.save(snapshot_dict)          # 응급 시작·이벤트마다·사람 확인·격상·사진마다
    plan = store.load()                # 시작할 때: None / ('resume', snap) / ('stale', snap)
    store.clear()                      # emergency_ended 를 큐에 넣을 때

스냅숏 (dict, JSON)
    event_id, source, severity, target [x, y] (사람 확인 뒤엔 사람 위치), nn (마지막 message 번호),
    start_mid (emergency_started message_id, 사진 게이트), capture_seq, photo_done (capture_done 보냄),
    started (epoch 초)

재전송 큐(Outbox)와 같은 SQLite 파일이라, 큐에 넣은 이벤트와 저장된 nn 이 같이 남는다.
→ 재시작 뒤 새 이벤트의 message_id 는 저장된 nn 다음 번호부터라 이미 보낸 것과 겹치지 않는다.
"""
import time

KEY = 'incident'


class IncidentStore:
    def __init__(self, outbox, max_resume_sec=3600.0, clock=time.time):
        self.box = outbox
        self.max_resume_sec = max_resume_sec
        self.clock = clock

    def save(self, snap):
        self.box.set_state(KEY, snap)

    def clear(self):
        self.box.del_state(KEY)

    def load(self):
        """저장된 응급이 없으면 None. 너무 오래됐으면 ('stale', snap), 아니면 ('resume', snap)."""
        r = self.box.get_state(KEY)
        if r is None:
            return None
        snap, _ = r
        if not snap.get('event_id'):
            return None
        age = self.clock() - (snap.get('started') or 0.0)
        return ('stale' if age > self.max_resume_sec else 'resume'), snap

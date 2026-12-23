"""heartbeat JSON 만들기와 서버 명령(heartbeat 응답) 처리. ROS 와 무관한 순수 파이썬.

기준: ref/02 인터페이스 정의표 'POST /api/robot/heartbeat', '서버 → 로봇 명령 (heartbeat 응답)'

    hb = HeartbeatBuilder(robot_id='tb3-01', map_id='home-01')
    body = hb.build(mode='patrol', pose=(1.0, 0.2, 0.0), room='living', nav_state='moving', ...)
    # body['seq'] 는 build 할 때마다 1 씩 증가 (전송 실패해도 증가 → 서버는 seq 간격으로 누락을 안다)

    cmds = CommandTracker(handlers={'end_emergency': fn})   # fn(cmd) -> (status, error)
    cmds.on_response(resp_json)          # 서버 응답 처리: ACK 확인, 새 명령 실행
    body['command_result'] = cmds.result_to_report()   # ACK 받을 때까지 매번 같은 결과
"""
import uuid
from datetime import datetime
from zoneinfo import ZoneInfo

MODES = ('patrol', 'emergency', 'charging', 'idle', 'error')
NAV_STATES = ('idle', 'moving', 'arrived', 'failed')
MODULE_NAMES = ('camera', 'navigation', 'pose_detection', 'microphone', 'speaker')
MODULE_STATES = ('ok', 'error', 'unknown')
MEDICATION_STATES = ('delivering', 'delivered', 'person_not_seen', 'aborted')

COMPLETED = 'completed'
FAILED = 'failed'
ERROR_MAX_LEN = 100                # 서버 command_result.error 최대 길이
_KEEP = object()


def now_iso(tz):
    """ISO 8601 + offset, 밀리초까지. 예: 2026-12-11T13:05:02.120+09:00"""
    return datetime.now(tz).isoformat(timespec='milliseconds')


def parse_iso(s):
    """서버가 보낸 시각 문자열 → aware datetime. Python 3.10 은 'Z' 를 못 읽어서 바꿔 준다."""
    if not s:
        return None
    return datetime.fromisoformat(s.replace('Z', '+00:00'))


def person_unavailable():
    """Step 4 전 / 카메라 관찰 불가: detected 는 null (미발견 false 와 구분)."""
    return {'detected': None, 'confidence': None, 'room': None, 'posture': 'unknown',
            'activity': 'unknown', 'observation_quality': 'unavailable', 'observed_at': None}


class HeartbeatBuilder:
    def __init__(self, robot_id, map_id, tz='Asia/Seoul', boot_id=None):
        self.robot_id = robot_id
        self.map_id = map_id
        self.tz = ZoneInfo(tz)
        # 프로세스가 시작될 때마다 새 boot_id → 서버는 '재시작'을 알고 seq 를 새로 센다
        self.boot_id = boot_id or uuid.uuid4().hex[:8]
        self.seq = 0
        self.medication = None

    def build(self, mode, pose, room, nav_state, battery=None, person=None, modules=None,
              event_id=None, command_result=None, docked=False, medication=_KEEP):
        if mode not in MODES:
            raise ValueError(f'mode={mode}')
        if nav_state not in NAV_STATES:
            raise ValueError(f'nav_state={nav_state}')
        if medication is not _KEEP:
            if medication is not None:
                if (not isinstance(medication, dict)
                        or not medication.get('command_id')
                        or medication.get('state') not in MEDICATION_STATES):
                    raise ValueError(f'medication={medication}')
                medication = {'command_id': str(medication['command_id']), 'state': medication['state']}
            self.medication = medication
        self.seq += 1
        mods = {m: 'unknown' for m in MODULE_NAMES}
        mods.update(modules or {})
        return {
            'robot_id': self.robot_id,
            'boot_id': self.boot_id,
            'seq': self.seq,
            'ts': now_iso(self.tz),
            'mode': mode,
            'event_id': event_id if mode == 'emergency' else None,   # 응급 중일 때만
            'map_id': self.map_id,
            # 위치 추정 불가면 pose·room 둘 다 null
            'pose': None if pose is None else
            {'x': round(pose[0], 3), 'y': round(pose[1], 3), 'yaw': round(pose[2], 3)},
            'room': room if pose is not None else None,
            'nav_state': nav_state,
            'battery': None if battery is None else round(min(max(battery, 0.0), 1.0), 3),
            'person': person or person_unavailable(),
            'modules': mods,
            'command_result': command_result,
            # interface G절 (12/14 새 필드): 독에 정차함. 서버가 이 값을 보고 Dobot 적재를 지시
            'docked': bool(docked),
            # interface G절 복약 배달 상태: 부팅 뒤 배달 전 null, 이후 마지막 값을 다음 배달까지 유지
            'medication': dict(self.medication) if self.medication is not None else None,
        }


class CommandTracker:
    """서버 명령 처리 규칙
    - 같은 command_id 는 한 번만 실행 (서버는 결과를 받을 때까지 같은 명령을 계속 실어 보냄)
    - expires_at 이 지난 명령은 실행하지 않고 failed(expired) 로 보고 (12/15 서버 회신, interface_memo I절)
    - 결과 {command_id, status, error} 는 서버가 ack_command_id 로 확인해 줄 때까지 매 heartbeat 에 다시 보고
    - guard(command) 가 오류 문자열을 돌려주면 실행하지 않고 failed(그 오류). 응급 중 거절(busy_emergency)에 사용
    - handlers 에 없는 명령은 failed(unsupported_command)
    """

    def __init__(self, handlers=None, tz='Asia/Seoul', logger=None, max_seen=200, guard=None):
        self.handlers = dict(handlers or {})
        self.guard = guard
        self.tz = ZoneInfo(tz)
        self.log = logger or (lambda msg: None)
        self._seen = []          # 실행(또는 무시)한 command_id, 오래된 것부터
        self._max_seen = max_seen
        self._unacked = None     # 보고할 결과 dict 또는 None

    def result_to_report(self):
        return dict(self._unacked) if self._unacked else None

    def on_response(self, resp):
        """heartbeat 응답 JSON 처리. 새로 실행한 명령이 있으면 그 dict 를 돌려준다."""
        if not isinstance(resp, dict):
            return None
        ack = resp.get('ack_command_id')
        if ack and self._unacked and self._unacked['command_id'] == ack:
            self.log(f'명령 결과 ACK: {ack}')
            self._unacked = None

        command = resp.get('command') or 'none'
        if command == 'none':
            return None
        cid = resp.get('command_id')
        if not cid:
            self.log(f'command_id 없는 명령 무시: {command}')
            return None
        if cid in self._seen:
            return None          # 이미 실행함. 결과는 _unacked 로 계속 보고 중
        self._remember(cid)

        exp = parse_iso(resp.get('expires_at'))
        expired = exp is not None and datetime.now(self.tz) > exp
        fn = self.handlers.get(command)
        blocked = self.guard(command) if self.guard and not expired else None
        if expired:
            status, error = FAILED, 'expired'
            self.log(f'만료된 명령: {cid} {command} (expires_at {resp.get("expires_at")}) → 실행 안 함')
        elif blocked:
            status, error = FAILED, blocked
        elif fn is None:
            status, error = FAILED, 'unsupported_command'
        else:
            try:
                status, error = fn(resp)
            except Exception as e:      # 핸들러 버그가 heartbeat 루프를 죽이지 않게
                self.log(f'명령 {cid} {command} 처리 중 오류: {type(e).__name__}: {e}')
                status, error = FAILED, 'internal_error'   # 자세한 내용은 로그에만 (서버는 정해진 코드만 표시)
        if error is not None:
            error = str(error)[:ERROR_MAX_LEN]   # 서버 제한 100자. 넘으면 heartbeat 전체가 400
        self._unacked = {'command_id': cid, 'status': status, 'error': error}
        self.log(f'명령 {cid} {command} → {status}{" (" + error + ")" if error else ""}')
        return resp

    def _remember(self, cid):
        self._seen.append(cid)
        if len(self._seen) > self._max_seen:
            self._seen.pop(0)

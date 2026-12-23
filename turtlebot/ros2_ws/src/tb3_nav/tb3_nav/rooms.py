"""방 정보(home-01_rooms.yaml) 읽기와 pose → room 판정.

ROS 에 의존하지 않는 순수 파이썬이라 윈도우에서도 pytest 로 바로 시험할 수 있다.

    rooms = RoomMap.load('home-01_rooms.yaml')
    rooms.room_of(0.1, 0.2)     # 'living' / 'bedroom' / None(어느 방에도 없음)
    rooms.goal_of('bedroom')    # (x, y, yaw 또는 None) 또는 None(없는 방)
    rooms.in_lying_zone(1.7, 0.6)   # 'bed' / 'sofa' / None
"""
import math
import yaml


def point_in_polygon(x, y, poly):
    """레이 캐스팅: 점에서 +x 방향으로 반직선을 쏴서 다각형 변과 몇 번 만나는지 센다.

    홀수 번이면 안, 짝수 번이면 밖. 꼭짓점 순서(시계/반시계)와 무관하다.
    경계 위의 점은 어느 쪽으로 나올지 정해져 있지 않으므로, 방이 맞닿는 경계(칸막이)는
    room_of 에서 '먼저 적힌 방'으로 정해진다.
    """
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):        # 이 변이 점의 y 높이를 가로지를 때만
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


class RoomMap:
    def __init__(self, data):
        self.map_id = data.get('map_id')
        self.rooms = {k: [tuple(p) for p in v] for k, v in (data.get('rooms') or {}).items()}
        # room_goals: [x, y] 또는 [x, y, yaw]. yaw 가 없거나 null 이면 go_to 가 '온 방향'으로 정한다
        self.goals = {k: (float(v[0]), float(v[1]), None if len(v) < 3 or v[2] is None else float(v[2]))
                      for k, v in (data.get('room_goals') or {}).items()}
        self.lying_zones = {k: [tuple(p) for p in v]
                            for k, v in (data.get('lying_allowed_zones') or {}).items()}
        # 사진 금지 방 (12/13 설계 결정 4번: 욕실). 응급 중에도 사진은 올리지 않고 실시간 영상만 유지
        self.no_photo = set(data.get('no_photo_rooms') or [])
        # 독 앞 목표점 (x, y, yaw) 또는 None (독 없는 맵). 12/14 독 대기
        d = (data.get('dock') or {}).get('front')
        if d and len(d) != 3:
            raise ValueError(f'rooms 파일 dock.front 는 [x, y, yaw] 세 값이어야 함: {d}')
        self.dock_front = None if not d else (float(d[0]), float(d[1]), float(d[2]))
        # 복약 배달 할머니 자리 (x, y) 또는 None
        ms = data.get('med_spot')
        if ms is not None and len(ms) != 2:
            raise ValueError(f'rooms 파일 med_spot 은 [x, y] 두 값이어야 함: {ms}')
        self.med_spot = None if not ms else (float(ms[0]), float(ms[1]))

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    def room_of(self, x, y):
        """좌표가 속한 방 이름. 어느 방에도 없으면 None (heartbeat room = null)."""
        if x is None or y is None:
            return None
        for name, poly in self.rooms.items():
            if point_in_polygon(x, y, poly):
                return name
        return None

    def goal_of(self, room):
        return self.goals.get(room)

    def bed_in_sight(self, robot_xy, pos, margin=0.10, overshoot=0.30, step=0.02):
        """낮은 침대 위 사람 찾기 (12/21 실물: 침대 10cm, 카메라 10.6cm).

        박스 아래점이 침대 높이에 떠 있으면 바닥 투영 pos 가 벽을 뚫고 수 m 밖으로 나간다 → 바닥에 있는 게 아니다.
        pos 가 벽보다 overshoot 넘게 멀고, 로봇에서 그 방향으로 벽까지 가는 길에 누워도 되는 구역이 있으면
        (구역 이름, 구역 안 첫 지점). 아니면 None → 바닥에 쓰러진 사람은 pos 가 방 안이라 여기 해당하지 않는다.
        """
        dx, dy = pos[0] - robot_xy[0], pos[1] - robot_xy[1]
        dist = math.hypot(dx, dy)
        if dist < step or self.room_of(*robot_xy) is None or self.room_of(*pos) is not None:
            return None
        hit, d = None, 0.0
        while d < dist:
            x, y = robot_xy[0] + dx * d / dist, robot_xy[1] + dy * d / dist
            if self.room_of(x, y) is None:
                return hit if dist - d > overshoot else None
            if hit is None:
                name = self.in_lying_zone(x, y, margin=margin)
                hit = (name, (x, y)) if name else None
            d += step
        return None

    def in_lying_zone(self, x, y, margin=0.0):
        """누워도 되는 구역(침대·소파) 이름. margin 만큼 바깥까지 구역으로 본다(사각형 구역 기준 근사)."""
        for name, poly in self.lying_zones.items():
            xs = [p[0] for p in poly]
            ys = [p[1] for p in poly]
            if margin > 0:
                if min(xs) - margin <= x <= max(xs) + margin and min(ys) - margin <= y <= max(ys) + margin:
                    return name
            elif point_in_polygon(x, y, poly):
                return name
        return None

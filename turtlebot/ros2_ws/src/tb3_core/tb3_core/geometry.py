"""카메라 영상 좌표 → 지도 좌표 (바닥 투영), 접근점·다시 보기 지점 계산. ROS 와 무관한 순수 파이썬.

깊이 카메라가 없으므로 '사람 박스 아래쪽 가운데 점은 바닥에 닿아 있다'고 가정하고,
카메라 높이(h)와 화각으로 그 점까지의 거리를 구한다. 아래 그림은 장착 각도 0 일 때이고,
실물은 좌우 틀어짐(yaw, + 왼쪽)·기울기(pitch, + 아래)를 넣어 보정한다 (tools/real/calib_solve.py 로 잰 값).

        카메라 ●───────────── 수평선(영상 가운데 줄 cy)
               │ ＼
             h │   ＼  영상에서 cy 보다 (v - cy) 픽셀 아래
               │     ＼
        바닥 ──┴───────● 사람 박스 아래점    거리 d = h · f / (v - cy),  f = (W/2) / tan(화각/2)

박스 아래점이 수평선보다 위(또는 거의 같은 높이)면 바닥에 닿아 있지 않다 → 침대·소파 위이거나 아주 멀다.
로봇 카메라가 낮아서(약 0.11m) 침대(0.15m) 위 사람은 박스 아래점이 수평선 위에 온다 → surface='furniture'.
거리 오차: 1픽셀 차이가 0.5m 에서 약 0.4cm, 2m 에서 약 6cm. 아레나(2m×3m) 안에서는 방·구역 판정에 충분하다.
"""
import math


class GroundProjector:
    def __init__(self, cam_height=0.107, cam_x=0.069, cam_y=-0.047, hfov=0.942, min_px=3.0, yaw=0.0, pitch=0.0):
        self.h = cam_height
        self.cx_off = cam_x            # base_footprint 기준 카메라 위치 (m)
        self.cy_off = cam_y
        self.hfov = hfov
        self.yaw = yaw                 # 카메라 장착 각도 (rad): 좌우 틀어짐 + 왼쪽, 기울기 + 아래
        self.pitch = pitch
        self.min_px = min_px           # 수평선 아래로 이만큼은 내려와야 바닥 점으로 인정

    def project(self, u, v, img_w, img_h, robot_pose):
        """영상 점 (u, v) → 지도 좌표 (x, y). 바닥 점이 아니면 None."""
        f = (img_w / 2.0) / math.tan(self.hfov / 2.0)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        dv = v - img_h / 2.0
        drop = cp * dv + sp * f                        # 기울기를 뺀 '수평선 아래 픽셀' (pitch 0 이면 dv)
        if drop < self.min_px:
            return None
        k = self.h / drop
        cf, cl = k * (cp * f - sp * dv), -k * (u - img_w / 2.0)   # 카메라 앞쪽, 왼쪽 (영상 오른쪽 = 로봇 오른쪽)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        fwd, left = cy * cf - sy * cl, sy * cf + cy * cl
        bx, by = self.cx_off + fwd, self.cy_off + left  # 로봇 좌표계
        rx, ry, ryaw = robot_pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        return rx + c * bx - s * by, ry + s * bx + c * by

    def person_ground(self, box, image_size, robot_pose):
        """사람 박스 → (지도 좌표 또는 None, surface). surface: floor / furniture / unknown"""
        if box is None or image_size is None or robot_pose is None:
            return None, 'unknown'
        x1, y1, x2, y2 = box
        w, h = image_size
        if y2 >= h - 2:
            # 박스가 영상 아래 끝에 잘림 → 진짜 아래점이 화면 밖(더 가까움). 바닥인 건 확실
            p = self.project((x1 + x2) / 2.0, y2, w, h, robot_pose)
            return p, 'floor'
        p = self.project((x1 + x2) / 2.0, y2, w, h, robot_pose)
        return p, ('floor' if p is not None else 'furniture')


def point_toward(target, frm, dist):
    """target 에서 frm 쪽으로 dist 만큼 떨어진 점과, 그 점에서 target 을 바라보는 yaw."""
    tx, ty = target
    dx, dy = frm[0] - tx, frm[1] - ty
    n = math.hypot(dx, dy)
    if n < 1e-6:
        dx, dy, n = 1.0, 0.0, 1.0
    px, py = tx + dx / n * dist, ty + dy / n * dist
    return px, py, math.atan2(ty - py, tx - px)


def side_views(target, robot_xy, dist, angles=(math.pi / 2, -math.pi / 2)):
    """target 둘레에서 지금 보는 방향을 angles 만큼 돌린 관찰 지점들 [(x, y, yaw)]. 능동 인지 '다시 보기'용."""
    tx, ty = target
    base = math.atan2(robot_xy[1] - ty, robot_xy[0] - tx)
    out = []
    for a in angles:
        th = base + a
        px, py = tx + dist * math.cos(th), ty + dist * math.sin(th)
        out.append((px, py, math.atan2(ty - py, tx - px)))
    return out


def disc_points(center, radius=0.15, step=0.05, z=0.1):
    """center 둘레 반지름 radius 원판을 step 간격 점들로 [(x, y, z)]. 누운 사람을 NAV2 가상 장애물로 넣을 때 씀
    (175mm 마네킹은 누우면 두께 5cm 라 라이다(0.132m)에 안 보여, 다시 보기 경로가 사람 위를 지날 수 있었다)."""
    cx, cy = center
    n = int(round(radius / step))
    out = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            dx, dy = i * step, j * step
            if dx * dx + dy * dy <= radius * radius + 1e-9:
                out.append((cx + dx, cy + dy, z))
    return out


def approach_candidates(target, robot_xy, dist, n, cost_fn, ok_fn=None, step_deg=15.0, max_cost=50, sep_deg=60.0,
                        avoid=(), avoid_dist=0.5):
    """대상 둘레 반지름 dist 원에서 정차할 빈 점 n 개 [(x, y, yaw)] (Step 6).

    cost_fn(x, y) → costmap 값(0~100, 99 내접·100 장애물, 모르면 None), ok_fn(x, y) → 방 안 등 추가 조건.
    빈 점(cost ≤ max_cost) 중 로봇에서 가까운 순으로, 서로 sep_deg 이상 떨어진 방향만 고른다
    (nav_failed 뒤 바로 옆 점을 또 고르거나, 다른 접근점이 같은 쪽에 몰리지 않게). yaw 는 대상을 바라봄.
    avoid: 이미 찾아본 자리들 — avoid_dist 안의 점은 뺌 (12/13 시뮬: 다른 접근점이 첫 자리에서 0.26m → 안 움직이고 '도착').
    """
    tx, ty = target
    cands = []
    k = int(round(360.0 / step_deg))
    for i in range(k):
        th = math.radians(i * step_deg)
        x, y = tx + dist * math.cos(th), ty + dist * math.sin(th)
        c = cost_fn(x, y)
        if c is None or c < 0 or c > max_cost:
            continue
        if ok_fn is not None and not ok_fn(x, y):
            continue
        if any(math.hypot(x - ax, y - ay) < avoid_dist for ax, ay in avoid):
            continue
        d = math.hypot(x - robot_xy[0], y - robot_xy[1]) if robot_xy is not None else 0.0
        cands.append((d, c, th, (x, y, math.atan2(ty - y, tx - x))))
    cands.sort(key=lambda t: (t[0], t[1]))
    out, ths = [], []
    for _, _, th, g in cands:
        if all(abs(math.atan2(math.sin(th - u), math.cos(th - u))) >= math.radians(sep_deg) - 1e-9 for u in ths):
            out.append(g)
            ths.append(th)
            if len(out) >= n:
                break
    if len(out) < n:
        # 방향 간격 조건으로 모자라면(좁은 아레나) 서로 avoid_dist 이상 떨어진 점으로 채움 (12/13 시뮬: 다른 접근점 1곳뿐)
        for _, _, th, g in cands:
            if g not in out and all(math.hypot(g[0] - o[0], g[1] - o[1]) >= avoid_dist for o in out):
                out.append(g)
                if len(out) >= n:
                    break
    return out


def look_from_rank(goal, target, robot_xy, look_from):
    """다시 보기 후보 goal(x, y, …)이 VLM 의 look_from 과 맞으면 0, 아니면 1 (정렬 키. 후보 순서만 바꾼다).
    left/right 는 로봇 카메라 영상 기준: 사람을 바라보는 로봇의 왼쪽으로 돌아가는 지점이 left.
    (사람 둘레 각도로는 지금 방향에서 음수 쪽 = 왼쪽, 양수 쪽 = 오른쪽.) closer 는 지금보다 사람에 가까운 지점."""
    if look_from not in ('left', 'right', 'closer'):
        return 0
    tx, ty = target
    if look_from == 'closer':
        return 0 if math.hypot(goal[0] - tx, goal[1] - ty) < math.hypot(robot_xy[0] - tx, robot_xy[1] - ty) else 1
    base = math.atan2(robot_xy[1] - ty, robot_xy[0] - tx)
    th = math.atan2(goal[1] - ty, goal[0] - tx)
    rel = math.atan2(math.sin(th - base), math.cos(th - base))
    return 0 if (rel < 0) == (look_from == 'left') else 1

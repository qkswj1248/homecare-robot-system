"""카메라 자동 보정 2/2: calib_collect.py 가 찍은 것으로 카메라 값을 계산 (노트북에서).

    python3 tools/real/calib_solve.py logs/calib/run1 --width 0.185 --height 0.185 --bottom 0.030
    python3 tools/real/calib_solve.py --selftest      # 정답을 아는 합성 데이터로 시험

--width/--height 검은 사각형 가로·세로(m), --bottom 바닥→검은 사각형 아랫변 가운데(m).
푸는 값: 초점거리(화각), 왜곡 k1, 카메라 위치 x·y·z, 좌우 틀어짐(yaw)·기울기(pitch)·roll. 영상 중심은 (320,240) 고정
(코드도 그렇게 가정한다. 실제 중심이 어긋난 만큼은 yaw·pitch 에 섞여 나온다).
hold=1 사진은 계산에 안 쓰고 오차 확인에만 쓴다. 설정 파일은 고치지 않고 결과만 출력·저장한다.
"""
import argparse
import json
import math
import os
import sys

os.environ.setdefault("OMP_NUM_THREADS", "1")       # 작은 행렬이라 여러 스레드가 오히려 느림
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
W, H = 640, 480
LIDAR_X = -0.064
OLD = {'camera_x': 0.069, 'camera_y': -0.047, 'camera_height': 0.107, 'camera_hfov': 0.942}
NAMES = ['f', 'k1', 'cx', 'cy', 'cz', 'yaw', 'pitch', 'roll', 'mx', 'my', 'm_yaw', 'm_pitch', 'm_roll', 'wall_d', 'wall_a']
S_PX, S_XY, S_YAW, S_WD, S_WA = 0.4, 0.004, math.radians(0.3), 0.004, math.radians(0.4)   # 잔차 기준 (표준편차)


def rot(yaw, pitch, roll):
    """x앞 y왼쪽 z위. pitch + = 아래를 봄."""
    cy, sy, cp, sp, cr, sr = (f(v) for v in (yaw, pitch, roll) for f in (math.cos, math.sin))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @
            np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


# DICT_4X4_50 ID 0 의 흑백 칸 (흰색 1, 검은 테두리 포함 6x6). 바깥 테두리는 여백이 없으면 배경과 붙어 모서리가 밀리므로
# 안쪽 칸의 꺾인 모서리만 쓴다.
BITS = np.pad(np.array([[1, 0, 1, 1], [0, 1, 0, 1], [0, 0, 1, 1], [0, 0, 1, 0]]), 1)


def _grid():
    out = []
    for r in range(1, 6):
        for c in range(1, 6):
            q = BITS[r - 1:r + 1, c - 1:c + 1]
            if q.sum() in (1, 3) or (q.sum() == 2 and q[0, 0] == q[1, 1]):
                out.append((c / 6, r / 6))
    return np.array(out)


GRID = _grid()               # 마커 왼쪽 위 (0,0) ~ 오른쪽 아래 (1,1) 비율


def board(size, uv=GRID):
    """마커 중심 기준 점들 (오른쪽, 위) m."""
    return np.c_[(uv[:, 0] - 0.5) * size[0], (0.5 - uv[:, 1]) * size[1]]


def marker_pts(p, size, uv=GRID):
    """시작 자세 좌표계의 마커 점들."""
    _, h, bottom = size
    b = board(size, uv)
    loc = np.c_[np.zeros(len(b)), -b[:, 0], b[:, 1]]
    return loc @ rot(*p[10:13]).T + np.array([p[8], p[9], bottom + h / 2])


def project(p, pose, pts):
    x, y, th = pose
    b = (pts - np.array([x, y, 0])) @ rot(th, 0, 0)
    c = (b - p[2:5]) @ rot(*p[5:8])
    z = np.maximum(c[:, 0], 1e-3)
    u, v = -c[:, 1] / z, -c[:, 2] / z
    d = 1 + p[1] * (u * u + v * v)
    return np.c_[W / 2 + p[0] * u * d, H / 2 + p[0] * v * d]


def wall_pred(p, pose):
    """라이다가 봐야 할 벽 (수직 거리, 각도). 벽: 시작 좌표계에서 방향 wall_a 쪽 거리 wall_d."""
    x, y, th = pose
    lx, ly = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
    return p[13] - lx * math.cos(p[14]) - ly * math.sin(p[14]), p[14] - th


def solve(shots, size):
    n = len(shots)

    def res(v):
        p, d = v[:15], v[15:].reshape(n, 3)
        pts = marker_pts(p, size)
        r = [d[:, :2].ravel() / S_XY, d[:, 2] / S_YAW, [p[1] / 0.3]]
        for s, dd in zip(shots, d):
            pose = np.array(s['pose']) + dd
            r.append(np.nan_to_num(project(p, pose, pts) - s['corners']).ravel() / S_PX)
            if s['wall']:
                wd, wa = wall_pred(p, pose)
                r.append([(s['wall'][0] - wd) / S_WD, (s['wall'][1] - wa) / S_WA])
        return np.concatenate(r)

    s0 = min(shots, key=lambda s: abs(s['pose'][0]) + abs(s['pose'][2]))
    d0, a0 = s0['wall'] or (0.5, 0.0)
    p0 = np.array([600, 0, .07, -.02, .107, 0, 0, 0, d0 + LIDAR_X, 0, a0, 0, 0, d0 + LIDAR_X, a0])
    v0 = np.r_[p0, np.zeros(3 * n)]
    sc = np.r_[[100, .1, .02, .02, .02, .05, .05, .05, .1, .1, .1, .1, .1, .1, .1], np.tile([.005, .005, .005], n)]
    o = least_squares(res, v0, x_scale=sc, loss='soft_l1', f_scale=2.0, max_nfev=200)
    cov = np.linalg.pinv(o.jac.T @ o.jac)
    return o.x[:15], np.sqrt(np.diag(cov))[:15], o


def angles(shot, sc):
    """스캔마다 점 개수가 1~2개 달라 각도 간격을 스캔별로 다시 계산."""
    span = shot['angle_inc'] * (len(shot['scans'][0]) - 1)
    return shot['angle_min'] + np.arange(len(sc)) * span / (len(sc) - 1)


def lidar_poses(raw):
    """라이다 전체를 서로 맞춰(ICP) 각 촬영 자리의 실제 위치를 구한다. 카펫에서는 후진 때 60cm 에 5cm 넘게 옆으로 미끄러져
    바퀴 오도메트리를 믿을 수 없었다 (2026-12-21 실측). 오도메트리는 시작값과 약한 기준으로만 쓴다."""
    def move(p, q):
        c, s = math.cos(p[2]), math.sin(p[2])
        return q @ np.array([[c, s], [-s, c]]) + p[:2]

    def cloud(shot):
        out = []
        for sc in shot['scans']:
            a, r = angles(shot, sc), np.array(sc)
            k = (r > 0.14) & (r < 3.5)
            out.append(np.c_[r[k] * np.cos(a[k]) + LIDAR_X, r[k] * np.sin(a[k])])
        P = np.vstack(out)
        return P[np.array([len(v) for v in cKDTree(P).query_ball_point(P, 0.03)]) >= 4]

    clouds = [cloud(x) for x in raw]
    poses, M = [np.array(raw[0]['pose'], float)], clouds[0]
    for j in range(1, len(raw)):
        o0, o1, last = np.array(raw[j - 1]['pose']), np.array(raw[j]['pose']), poses[-1]
        turn = rot(last[2] - o0[2], 0, 0)[:2, :2]
        p = init = np.r_[last[:2] + turn @ (o1 - o0)[:2], last[2] + (o1 - o0)[2]]
        tree = cKDTree(M)
        nb = M[tree.query(M, 16)[1]]
        w, v = np.linalg.eigh(np.einsum('nij,nik->njk', nb - nb.mean(1, keepdims=True), nb - nb.mean(1, keepdims=True)) / 15)
        N, flat = v[:, :, 0], (w[:, 0] < 0.15 * w[:, 1]) & (w[:, 0] < 0.006 ** 2)
        for th in (.15, .10, .06, .04, .04, .03, .03, .03):
            d, i = tree.query(move(p, clouds[j]))
            k = (d < th) & flat[i]
            p = least_squares(lambda u: np.r_[((move(u, clouds[j][k]) - M[i[k]]) * N[i[k]]).sum(1) / 0.005,
                                              (u - init) / [0.03, 0.03, math.radians(1.5)]], p, loss='soft_l1').x
        poses.append(p)
        q = move(p, clouds[j])
        M = np.vstack([M, q[tree.query(q)[0] > 0.015]])
    return poses


def fit_wall(shot):
    """마커 근처 라이다 점에 직선을 맞춰 (수직 거리, 벽 방향 각도). 못 맞추면 None."""
    pts = []
    for sc in shot['scans']:
        a = angles(shot, sc)
        a = np.remainder(a + math.pi, 2 * math.pi) - math.pi
        r = np.array(sc)
        x, y, th = shot['pose']                  # 시작 좌표계에서 마커 근처 폭 34cm 만 (그 밖은 다른 면일 수 있음)
        side = y + LIDAR_X * math.sin(th) + r * np.sin(a + th)
        ok = (abs(a) < math.radians(50)) & (abs(side) < 0.17) & (r > 0.13) & (r < 2.5)
        pts.append(np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])
    P = np.concatenate(pts)
    if len(P) < 30:
        return None
    rng = np.random.default_rng(0)
    best = None
    for _ in range(200):
        i, j = rng.choice(len(P), 2, replace=False)
        t = P[j] - P[i]
        L = np.linalg.norm(t)
        if L < 0.05:
            continue
        nrm = np.array([t[1], -t[0]]) / L
        ok = abs((P - P[i]) @ nrm) < 0.008
        if best is None or ok.sum() > best.sum():
            best = ok
    if best is None or best.sum() < 0.6 * len(P):
        return None
    q = P[best]
    c = q.mean(0)
    nrm = np.linalg.svd(q - c)[2][1]
    if nrm[0] < 0:
        nrm = -nrm
    return float(c @ nrm), float(math.atan2(nrm[1], nrm[0]))


def find(g):
    """흑백 무늬를 크기를 바꿔 가며 찾아 (단위 정사각형→px) 대강 위치. 흰 여백이 잘려도 됨. 없으면 None."""
    best = (0.0, None)
    tpl0 = np.kron(BITS, np.ones((16, 16))).astype(np.float32)[8:-8, 8:-8]     # 바깥 테두리는 절반만
    for side in np.geomspace(60, 420, 34):                                    # 마커 한 변 px
        k = min(1.0, 100 / side)
        im = cv2.resize(g, None, fx=k, fy=k, interpolation=cv2.INTER_AREA).astype(np.float32)
        n = int(round(side * k * 5 / 6))
        if n >= min(im.shape):
            continue
        r = cv2.matchTemplate(im, cv2.resize(tpl0, (n, n), interpolation=cv2.INTER_AREA), cv2.TM_CCOEFF_NORMED)
        _, v, _, (x, y) = cv2.minMaxLoc(r)
        if v > best[0]:
            best = (v, (x / k - side / 12, y / k - side / 12, side))
    if best[0] < 0.6:
        return None
    x, y, side = best[1]
    return np.array([[side, 0, x], [0, side, y], [0, 0, 1.0]])


def align(g, M):
    """대강 찾은 마커 위치 M(단위 정사각형→px)을 무늬 전체 겹치기(ECC)로 다듬는다."""
    n = 40                                       # 칸 하나의 px (펼친 그림에서)
    S = np.diag([1 / (6.0 * n), 1 / (6.0 * n), 1.0])
    mask = np.zeros((6 * n, 6 * n), np.uint8)
    mask[n // 2:-n // 2, n // 2:-n // 2] = 255   # 바깥 테두리 절반은 배경이 섞일 수 있어 뺌
    for mode, blur in ((cv2.MOTION_AFFINE, n / 3), (cv2.MOTION_HOMOGRAPHY, n / 8)):
        flat = cv2.warpPerspective(g, M @ S, (6 * n, 6 * n), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        tpl = cv2.GaussianBlur(np.kron(BITS, np.ones((n, n))).astype(np.float32), (0, 0), blur)
        w0 = np.eye(3, dtype=np.float32)[:2 if mode == cv2.MOTION_AFFINE else 3]
        try:
            cc, w = cv2.findTransformECC(tpl, cv2.GaussianBlur(flat.astype(np.float32) / 255, (0, 0), blur), w0, mode,
                                         (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 150, 1e-6), mask, 1)
        except cv2.error:
            return None
        if len(w) == 2:
            w = np.vstack([w, [0, 0, 1]])
        M = M @ S @ w.astype(np.float64) @ np.linalg.inv(S)
    return M if cc > 0.85 else None


def detect(path, M=None):
    """마커 안쪽 칸 모서리 (GRID 순서) px 와 위치 M. 못 찾으면 (None, None). M: 같은 자리 앞 사진의 위치(있으면 찾기 생략)."""
    g = (cv2.imread(path) if isinstance(path, str) else path)[:, :, 2]                # 빨강 채널: 검은 마커와 색 있는 배경이 잘 갈림
    M = find(g) if M is None else M
    M = None if M is None else align(g, M)
    if M is None:
        return None, None
    uv = GRID.reshape(-1, 1, 2).astype(np.float32)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 0.005)
    for _ in range(2):                           # 무늬 겹치기 위치 → 모서리로 끌어당김 → 다시 맞춤
        guess = cv2.perspectiveTransform(uv, M).astype(np.float32)
        if guess.min() < 8 or guess[..., 0].max() > W - 9 or guess[..., 1].max() > H - 9:
            return None, None
        o = cv2.perspectiveTransform(np.float32([[[0, 0], [1, 0], [1, 1], [0, 1]]]), M)[0]
        cell = min(np.linalg.norm(o[i] - o[i - 1]) for i in range(4)) / 6
        k = int(max(2, min(9, cell * 0.25)))
        pts = cv2.cornerSubPix(g, guess.copy(), (k, k), (-1, -1), crit)
        M2, ok = cv2.findHomography(uv, pts, cv2.RANSAC, 1.5)
        if M2 is None or ok.sum() < 0.7 * len(uv):
            return None, None
        M = M2
    err = np.linalg.norm(cv2.perspectiveTransform(uv, M) - pts, axis=2).ravel()
    pts = pts.reshape(-1, 2).astype(float)
    pts[err > 1.5] = np.nan                      # 튄 점만 뺌
    return (pts, M) if (err <= 1.5).sum() >= 11 else (None, None)


def load(d):
    raw = json.load(open(os.path.join(d, 'shots.json')))['shots']
    odo = [r['pose'] for r in raw]
    for r, q in zip(raw, lidar_poses(raw)):
        r['pose'] = q.tolist()
    slip = np.array([np.array(r['pose']) - o for r, o in zip(raw, odo)])
    k = int(np.argmax(np.hypot(slip[:, 0], slip[:, 1])))
    print(f'바퀴 미끄러짐 (라이다 - 오도메트리): 최대 앞뒤 {1000 * slip[k, 0]:+.0f}mm, 좌우 {1000 * slip[k, 1]:+.0f}mm → 라이다 위치 사용')
    out, jit = [], []
    for s in raw:
        cs, M = [], None
        for f in s['images']:
            c, m = detect(os.path.join(d, f), M)
            if c is not None:
                cs.append(c)
                M = m
        if not cs:
            continue
        jit.append(np.nanmean(np.std(cs, axis=0)))
        out.append({'pose': s['pose'], 'hold': s['hold'], 'corners': np.mean(cs, axis=0), 'wall': fit_wall(s)})
    print(f'촬영 {len(raw)}곳 중 마커 사용 {len(out)}곳, 벽 직선 {sum(s["wall"] is not None for s in out)}곳, '
          f'모서리 흔들림 {np.mean(jit) if jit else float("nan"):.2f}px')
    return out


def code_estimate(corners, size, v):
    """robot_node 와 같은 방식(핀홀, 왜곡·각도 0 가정)으로 마커 중심의 (앞, 왼쪽)."""
    f = W / 2 / math.tan(v['camera_hfov'] / 2)
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    obj = np.c_[board(size), np.zeros(len(GRID))]
    ok = np.isfinite(corners).all(axis=1)
    _, _, t = cv2.solvePnP(obj[ok], corners[ok].astype(np.float64), K, None)
    return v['camera_x'] + t[2, 0], v['camera_y'] - t[0, 0]


def check(p, hold, size):
    """검증 사진: 재투영 오차(px), 코드 방식 마커 위치 오차(mm) [기존 값, 새 값]."""
    pts = marker_pts(p, size)
    px, old, new = [], [], []
    nv = values(p)
    for s in hold:
        px.append(np.linalg.norm(project(p, s['pose'], pts) - s['corners'], axis=1))
        px[-1] = np.nanmean(px[-1])
        x, y, th = s['pose']
        t = ((np.array([p[8], p[9], 0]) - [x, y, 0]) @ rot(th, 0, 0))[:2]
        for L, v in ((old, OLD), (new, nv)):
            L.append(1000 * (np.array(code_estimate(s['corners'], size, v)) - t))
    return np.array(px), np.array(old), np.array(new)


def values(p):
    return {'camera_x': float(p[2]), 'camera_y': float(p[3]), 'camera_height': float(p[4]),
            'camera_hfov': float(2 * math.atan(W / 2 / p[0]))}


def report(p, sd, shots, size, out=None):
    v = values(p)
    dhf = sd[0] * W / (p[0] ** 2 + (W / 2) ** 2)
    print('\n값               기존      보정      계산상 오차(1σ)')
    for k, e in (('camera_x', sd[2]), ('camera_y', sd[3]), ('camera_height', sd[4]), ('camera_hfov', dhf)):
        print(f'{k:<15}{OLD[k]:8.4f}  {v[k]:8.4f}   ±{e:.4f}')
    for i, k in ((5, '좌우 틀어짐'), (6, '기울기(+아래)'), (7, 'roll')):
        print(f'{k:<12} 0(가정)  {math.degrees(p[i]):+7.2f}°   ±{math.degrees(sd[i]):.2f}°')
    print(f'왜곡 k1        0(가정)  {p[1]:+7.3f}    ±{sd[1]:.3f}   화면 가장자리 {p[1] * (W / 2 / p[0]) ** 3 * p[0]:+.1f}px')
    hold = [s for s in shots if s['hold']]
    if hold:
        px, old, new = check(p, hold, size)
        print(f'\n검증 사진 {len(hold)}곳 (계산에 안 씀): 모서리 오차 평균 {px.mean():.2f}px, 최대 {px.max():.2f}px')
        for n, e in (('기존 값', old), ('새 값 4개', new)):
            print(f'  지금 코드 방식 마커 위치 오차 [{n}] 앞뒤 평균 {e[:, 0].mean():+.0f}mm 최대 {abs(e[:, 0]).max():.0f}mm, '
                  f'좌우 평균 {e[:, 1].mean():+.0f}mm 최대 {abs(e[:, 1]).max():.0f}mm')
    side = 2000 * math.tan(abs(p[5]))
    ang = math.atan(v['camera_height'] / 2.0)
    far = v['camera_height'] / math.tan(ang + p[6]) if ang + p[6] > 0.01 else float('inf')
    print(f'\n각도를 0으로 둘 때 2m 앞 사람 위치 오차: 좌우 {side:.0f}mm, 실제 거리는 {far:.2f}m')
    if out:
        json.dump({'values': v, 'yaw_deg': math.degrees(p[5]), 'pitch_deg': math.degrees(p[6]), 'roll_deg': math.degrees(p[7]),
                   'k1': float(p[1]), 'sd': dict(zip(NAMES, map(float, sd))), 'size': size}, open(out, 'w'), indent=1)
        print('저장', out)


def selftest():
    """정답을 아는 합성 데이터 (오도메트리·라이다·모서리 잡음, 오도메트리 거리 1% 오차) 6벌."""
    sys.path.insert(0, HERE)
    true = np.array([575, 0.12, .074, -.012, .098, math.radians(1.5), math.radians(-2), math.radians(.7),
                     .44, .02, math.radians(3.5), math.radians(1), math.radians(-2), .441, math.radians(3.5)])
    size = (0.185, 0.184, 0.03)
    errs = []
    for seed in range(6):
        g = np.random.default_rng(seed)
        shots = []
        plan = [(b, t, 0) for b in (0, .15, .3, .45, .6) for t in (0, .5, 1, -.5, -1)]
        plan += [(b, t, 1) for b in (.525, .375, .225, .075) for t in (0, .7, -.7)]
        for b, fr, hold in plan:
            th = math.radians(fr * min(18, 25 - math.degrees(math.atan(.1 / (.37 + b)))))
            pose = np.array([-b, g.normal(0, .002), th])
            c = project(true, pose, marker_pts(true, size)) + g.normal(0, .15, (len(GRID), 2))
            if c.min() < 6 or c[:, 0].max() > W - 7 or c[:, 1].max() > H - 7:
                continue
            wd, wa = wall_pred(true, pose)
            od = pose * [1.01, 1, 1.003] + g.normal(0, [.0015, .0015, math.radians(.1)])
            shots.append({'pose': od.tolist(), 'hold': hold, 'corners': c,
                          'wall': (wd + g.normal(0, .002), wa + g.normal(0, math.radians(.2)))})
        p, sd, _ = solve([s for s in shots if not s['hold']], size)
        errs.append(p - true)
    report(p, sd, shots, size)
    e = np.abs(errs).max(0)
    print(f'\n[selftest] 6벌 최대 오차: 화각 {math.degrees(e[0] * W / (575 ** 2 + 320 ** 2)):.2f}°, x {1000 * e[2]:.1f}mm, y {1000 * e[3]:.1f}mm, '
          f'높이 {1000 * e[4]:.1f}mm, yaw {math.degrees(e[5]):.2f}°, pitch {math.degrees(e[6]):.2f}°, k1 {e[1]:.3f}')
    ok = e[0] < 12 and max(e[2:5]) < .012 and max(e[5:7]) < math.radians(.6)
    print('[selftest]', 'OK' if ok else 'FAIL')
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir', nargs='?')
    ap.add_argument('--width', type=float)
    ap.add_argument('--height', type=float)
    ap.add_argument('--bottom', type=float)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.dir or None in (a.width, a.height, a.bottom):
        ap.error('폴더와 --width --height --bottom (m) 필요')
    size = (a.width, a.height, a.bottom)
    shots = load(a.dir)
    fit = [s for s in shots if not s['hold']]
    if len(fit) < 10:
        print(f'쓸 수 있는 보정 사진이 {len(fit)}곳뿐 (10곳 이상 필요)')
        return 1
    p, sd, _ = solve(fit, size)
    report(p, sd, shots, size, os.path.join(a.dir, 'result.json'))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

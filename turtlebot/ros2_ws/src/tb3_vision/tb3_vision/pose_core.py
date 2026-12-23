"""한 프레임 YOLO Pose 추론 + 자세 단서 계산 (ROS 무관). 윈도우 웹캠 스크립트와 ROS 노드가 같이 쓴다.

    det = PoseDetector(model='yolo26m-pose.pt', imgsz=640, device='0', rotate='fallback')
    fr = det.infer(bgr_image)          # FrameResult: conf, box, keypoints, torso_deg, frame_posture ...

회전 추론(rotate)
  누운 사람은 학습 데이터 대부분이 '선 사람'이라 원본 방향에서는 잘 못 잡는다. 영상을 ±90° 돌리면
  누운 사람이 선 사람처럼 보여서 잡힌다(12/12 마네킹 실측: 50cm 옆으로 누움 0% → m 모델 100%).
  - off:      원본만
  - fallback: 원본에서 '확정 누운 사람'이 없으면 ±90° 두 장을 더 추론 (기본. 원본에서 확정 누움을 찾았을 때만 1장)
  - always:   항상 3장
  세 방향의 검출을 모두 원본 좌표로 되돌려 합치고(같은 사람은 IoU 로 하나만), 아래 '사람 고르기'로 한 명을 고른다.

사람 고르기 (12/13 설계 결정 7번, step/design_decisions.md)
  예전에는 conf 최고 한 명만 골라서, 서 있는 사람(conf 0.9)이 보이면 회전 추론도 안 하고 바닥에 누운 사람을 버렸다
  (쓰러진 할머니 곁에서 아이가 흔드는 장면, TV 속 서 있는 사람, 방문 요양보호사).
  - fallback 회전 조건: 원본에서 '확정(person_conf) + lying' 인 사람이 없으면 회전한다 (서 있는 사람만 있어도 회전)
  - 주 대상: 누움 후보(lying 이고 conf >= cand_conf)를 conf 와 상관없이 우선, 그중 conf 최고. 없으면 conf 최고
  - 나머지 확정 사람은 others 로 넘긴다 → PostureTracker 가 '누운 사람 곁에 다른 사람'을 판단

프레임 하나의 자세(frame_posture) — 시간 누적 확정은 posture.py 의 PostureTracker 가 한다
  - lying:    몸통 축(어깨 중심 ↔ 엉덩이 중심)이 수평에서 torso_deg(35°) 이내. 몸통이 안 보이면 bbox W/H > 1.25
              단, 허벅지가 세로(bend_min_thigh_deg 60° 이상)이고 무릎이 엉덩이보다 아래면 허리 굽힘 → unknown
              (12/12 웹캠: 옆모습 숙이기 10/10 이 lying 확정. 누운 사람은 다리도 눕고, 무릎을 세워도 무릎이 위)
  - sitting:  몸통은 세워져 있고 허벅지(엉덩이→무릎)가 수평에 가까움(45° 이내)
  - standing: 몸통 세워짐 + 허벅지가 보이고 세로(standing_min_thigh_deg 60° 이상) + bbox W/H <= standing_max_aspect(0.8)
              (다리가 화면 밖·가려짐이면 서 있는지 앉았는지 모름 → unknown. 12/12 웹캠: 침대에 앉아 무릎이
               안 보이자 standing 오판 3/10)
              (발이 카메라 쪽으로 누운 사람은 단축 때문에 몸통이 세로로 보여 '서 있음'으로 오판된다.
               실측: 서 있음 W/H 0.49, 발이 카메라 쪽 누움 0.94 → 박스가 넓으면 서 있다고 하지 않고 unknown)
  - unknown:  판단할 키포인트 부족
"""
import math
import time
from dataclasses import dataclass, field

import cv2
import numpy as np

# COCO 17 키포인트
NOSE, LEYE, REYE, LEAR, REAR = 0, 1, 2, 3, 4
LSHO, RSHO, LHIP, RHIP, LKNE, RKNE = 5, 6, 11, 12, 13, 14
SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 1), (0, 2), (1, 3), (2, 4)]


@dataclass
class FrameResult:
    conf: float = 0.0                 # 가장 확신 높은 사람의 conf (없으면 0)
    variant: str = ''                 # orig / cw / ccw (어느 방향에서 찾았나)
    box: list = None                  # [x1, y1, x2, y2] 원본 좌표
    kc: list = None                   # 키포인트 conf 17개
    kx: list = None                   # 키포인트 좌표 17×2 (원본)
    kps: int = 0                      # conf>=kp_ok 키포인트 수
    aspect: float = None              # bbox W/H
    torso_deg: float = None           # 몸통 축 각도, 0=수평 90=수직
    thigh_deg: float = None
    frame_posture: str = 'unknown'
    face_ok: bool = False             # 코 + 눈 1 + 귀 1 (사진 유효 조건, Step 6)
    confs: dict = field(default_factory=dict)   # 방향별 conf
    others: list = field(default_factory=list)  # 주 대상 말고 확정(person_conf) 사람들 [{conf, box, posture}]
    brightness: float = None          # 영상 평균 밝기 0~255 (어두움 판단, 12/13 설계 결정 3번)
    infer_ms: float = 0.0
    width: int = 0
    height: int = 0


def unrotate(pts, variant, W, H):
    """회전 영상의 점 (N,2) → 원본 좌표 (W,H 는 원본 크기).
    시계 90°:  원본 (x,y) → 회전 (H-y, x)  ⇒ x = v, y = H - u
    반시계 90°: 원본 (x,y) → 회전 (y, W-x)  ⇒ x = W - v, y = u"""
    u, v = pts[:, 0], pts[:, 1]
    if variant == 'cw':
        return np.stack([v, H - u], axis=1)
    if variant == 'ccw':
        return np.stack([W - v, u], axis=1)
    return pts


def axis_deg(a, b):
    """두 점을 잇는 선이 수평과 이루는 각 (0~90°)."""
    dx, dy = a - b
    return math.degrees(math.atan2(abs(dy), abs(dx)))


def classify(kc, kx, box, kp_ok=0.5, torso_lying_deg=35.0, aspect_lying=1.25,
             torso_upright_deg=55.0, thigh_sitting_deg=45.0, standing_max_aspect=0.8,
             standing_min_thigh_deg=60.0, bend_min_thigh_deg=60.0):
    """키포인트·박스 → (frame_posture, torso_deg, thigh_deg, aspect, face_ok, kps)."""
    x1, y1, x2, y2 = box
    aspect = (x2 - x1) / max(y2 - y1, 1.0)

    def center(*idx):
        pts = [kx[k] for k in idx if kc[k] >= kp_ok]
        return np.mean(pts, axis=0) if pts else None
    sh, hp, kn = center(LSHO, RSHO), center(LHIP, RHIP), center(LKNE, RKNE)
    torso = axis_deg(sh, hp) if sh is not None and hp is not None else None
    thigh = axis_deg(hp, kn) if hp is not None and kn is not None else None

    if torso is not None:
        if torso <= torso_lying_deg:
            # 허리 굽힘: 몸통은 수평이지만 다리로 서 있음 (무릎이 엉덩이 아래쪽, 허벅지 세로)
            bent = thigh is not None and thigh >= bend_min_thigh_deg and kn[1] > hp[1]
            posture = 'unknown' if bent else 'lying'
        elif torso >= torso_upright_deg:
            if thigh is not None and thigh <= thigh_sitting_deg:
                posture = 'sitting'
            elif thigh is not None and thigh >= standing_min_thigh_deg and aspect <= standing_max_aspect:
                posture = 'standing'
            else:
                # 다리가 안 보임 / 허벅지 45~60° 애매 / 몸통은 세로인데 박스가 넓음(단축된 누운 자세일 수 있음)
                posture = 'unknown'
        else:
            posture = 'unknown'       # 35~55°: 숙이기·넘어지는 중 등 애매
    else:
        posture = 'lying' if aspect > aspect_lying else 'unknown'
    face_ok = bool(kc[NOSE] >= kp_ok and max(kc[LEYE], kc[REYE]) >= kp_ok and max(kc[LEAR], kc[REAR]) >= kp_ok)
    return posture, torso, thigh, float(aspect), face_ok, int((np.asarray(kc) >= kp_ok).sum())


def brightness(frame):
    """영상 평균 밝기 (0~255). 1/8 로 줄여서 계산 (프레임당 1ms 미만)."""
    small = cv2.resize(frame, (max(1, frame.shape[1] // 8), max(1, frame.shape[0] // 8)), interpolation=cv2.INTER_AREA)
    return round(float(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).mean()), 1)


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def select_people(people, cand_conf=0.30, person_conf=0.55, dup_iou=0.5):
    """여러 방향에서 찾은 사람들(원본 좌표, posture 계산됨) → (주 대상, 나머지 확정 사람 목록).
    people: [{'conf', 'box', 'posture', ...}]. 같은 사람(IoU >= dup_iou)은 conf 높은 쪽 하나만 남긴다.
    주 대상은 누움 후보 우선 (서 있는 사람 때문에 바닥에 누운 사람을 버리지 않게)."""
    kept = []
    for p in sorted(people, key=lambda p: -p['conf']):
        if all(iou(p['box'], k['box']) < dup_iou for k in kept):
            kept.append(p)
    if not kept:
        return None, []
    main = max(kept, key=lambda p: (p['posture'] == 'lying' and p['conf'] >= cand_conf, p['conf']))
    others = [p for p in kept if p is not main and p['conf'] >= person_conf]
    return main, others


class PoseDetector:
    def __init__(self, model='yolo26m-pose.pt', imgsz=640, device='0', rotate='fallback',
                 min_conf=0.10, person_conf=0.55, cand_conf=0.30, kp_ok=0.5, torso_lying_deg=35.0, aspect_lying=1.25,
                 torso_upright_deg=55.0, thigh_sitting_deg=45.0, standing_max_aspect=0.8,
                 standing_min_thigh_deg=60.0, bend_min_thigh_deg=60.0):
        from ultralytics import YOLO      # 무거운 import 는 여기서 (단위 테스트는 이 클래스 없이 돎)
        self.model = YOLO(model)
        self.imgsz, self.device, self.rotate = imgsz, device, rotate
        self.min_conf, self.person_conf, self.cand_conf, self.kp_ok = min_conf, person_conf, cand_conf, kp_ok
        self.cls_args = dict(kp_ok=kp_ok, torso_lying_deg=torso_lying_deg, aspect_lying=aspect_lying,
                             torso_upright_deg=torso_upright_deg, thigh_sitting_deg=thigh_sitting_deg,
                             standing_max_aspect=standing_max_aspect, standing_min_thigh_deg=standing_min_thigh_deg,
                             bend_min_thigh_deg=bend_min_thigh_deg)

    def warmup(self, w=640, h=480):
        img = np.zeros((h, w, 3), np.uint8)
        for _ in range(2):
            self._predict([img, cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)])

    def _predict(self, imgs):
        return self.model.predict(imgs, imgsz=self.imgsz, conf=self.min_conf, device=self.device, verbose=False)

    def _people(self, res, variant, W, H):
        """한 방향 추론 결과의 모든 사람 → 원본 좌표로 되돌리고 자세까지 계산한 dict 목록."""
        if res.boxes is None or len(res.boxes) == 0:
            return []
        confs = res.boxes.conf.cpu().numpy()
        boxes = res.boxes.xyxy.cpu().numpy()
        kcs, kxs = res.keypoints.conf.cpu().numpy(), res.keypoints.xy.cpu().numpy()
        out = []
        for i in range(len(confs)):
            b = unrotate(boxes[i].reshape(2, 2), variant, W, H)
            box = [float(b[:, 0].min()), float(b[:, 1].min()), float(b[:, 0].max()), float(b[:, 1].max())]
            kx = unrotate(kxs[i], variant, W, H)
            posture, torso, thigh, aspect, face_ok, kps = classify(kcs[i], kx, box, **self.cls_args)
            out.append({'conf': float(confs[i]), 'variant': variant, 'box': box, 'kc': kcs[i], 'kx': kx,
                        'posture': posture, 'torso': torso, 'thigh': thigh, 'aspect': aspect,
                        'face_ok': face_ok, 'kps': kps})
        return out

    def infer(self, frame):
        H, W = frame.shape[:2]
        t0 = time.perf_counter()
        people = self._people(self._predict(frame)[0], 'orig', W, H)
        confs = {'orig': max((p['conf'] for p in people), default=0.0)}
        sure_lying = any(p['conf'] >= self.person_conf and p['posture'] == 'lying' for p in people)
        need_rot = self.rotate == 'always' or (self.rotate == 'fallback' and not sure_lying)
        if need_rot:
            # 두 장을 한 번에(batch) 넣어 GPU 호출을 줄인다. 회전 영상은 크기가 H×W 로 같아 batch 가능
            rs = self._predict([cv2.rotate(frame, cv2.ROTATE_90_CLOCKWISE),
                                cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)])
            for name, r in (('cw', rs[0]), ('ccw', rs[1])):
                ps = self._people(r, name, W, H)
                confs[name] = max((p['conf'] for p in ps), default=0.0)
                people += ps
        fr = FrameResult(confs={k: round(v, 3) for k, v in confs.items()},
                         infer_ms=(time.perf_counter() - t0) * 1000, width=W, height=H,
                         brightness=brightness(frame))
        main, others = select_people(people, self.cand_conf, self.person_conf)
        if main is None:
            return fr
        fr.conf, fr.variant, fr.box = main['conf'], main['variant'], main['box']
        fr.kc, fr.kx = main['kc'].tolist(), main['kx'].tolist()
        fr.kps, fr.aspect, fr.torso_deg, fr.thigh_deg = main['kps'], main['aspect'], main['torso'], main['thigh']
        fr.frame_posture, fr.face_ok = main['posture'], main['face_ok']
        fr.others = [{'conf': round(p['conf'], 3), 'box': p['box'], 'posture': p['posture']} for p in others]
        return fr


def draw(frame, fr, obs=None, kp_ok=0.5, cand_conf=0.30, person_conf=0.55):
    """판정 결과를 그린 영상 (발표 자료 녹화·디버그용). obs 는 PostureTracker 출력(선택)."""
    vis = frame.copy()
    if fr.box is not None:
        x1, y1, x2, y2 = [int(v) for v in fr.box]
        col = (0, 220, 0) if fr.conf >= person_conf else ((0, 200, 255) if fr.conf >= cand_conf else (0, 80, 255))
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        cv2.putText(vis, f'{fr.conf:.2f} [{fr.variant}] {fr.frame_posture}', (x1, max(y1 - 6, 62)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
        kc, kx = fr.kc, np.asarray(fr.kx).astype(int)
        for i, j in SKELETON:
            if kc[i] >= kp_ok and kc[j] >= kp_ok:
                cv2.line(vis, tuple(kx[i]), tuple(kx[j]), (255, 160, 0), 2, cv2.LINE_AA)
        for k in range(17):
            if kc[k] >= kp_ok:
                cv2.circle(vis, tuple(kx[k]), 3, (0, 255, 0) if k <= 4 else (255, 80, 255), -1)
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 52), (18, 20, 24), -1)
    if obs is not None:
        det = {True: 'DETECTED', False: 'none', None: 'n/a'}[obs['detected']]
        l1 = (f"{det} conf {obs['confidence'] or 0:.2f} | posture {obs['posture']} "
              f"(lying {obs['lying_ratio']:.0%}) | {obs['activity']} | {obs['observation_quality']}")
    else:
        l1 = f'conf {fr.conf:.2f} {fr.frame_posture}'
    l2 = ' '.join(f'{k} {v:.2f}' for k, v in fr.confs.items()) + \
        f" | torso {fr.torso_deg if fr.torso_deg is None else round(fr.torso_deg)} | face {'OK' if fr.face_ok else '--'}" \
        f' | {fr.infer_ms:.0f}ms'
    cv2.putText(vis, l1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 220, 0) if obs and obs['detected'] else
                (230, 230, 230), 1, cv2.LINE_AA)
    cv2.putText(vis, l2, (8, 43), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (200, 200, 200), 1, cv2.LINE_AA)
    return vis

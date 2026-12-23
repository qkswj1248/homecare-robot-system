"""프레임별 결과를 시간 누적해 heartbeat person 필드를 만든다 (ROS·YOLO 무관, 순수 파이썬).

    tr = PostureTracker(window_sec=2.0, lying_ratio=0.7)
    tr.update(frame_result, t=time.monotonic())          # 프레임마다
    obs = tr.observation(now_t, observed_at=iso문자열)    # → person 필드 + 내부용 값

창(window)은 프레임 수가 아니라 '시간(초)'이다. 같은 12프레임이라도 Pi 카메라(약 5fps)는 2.4초,
웹캠(14fps)은 0.86초라서, 프레임 기준이면 입력에 따라 숙이기를 누움으로 확정하는 정도가 달라진다
(12/12 변경). 명세의 '10~15프레임'은 Pi 5fps 기준 2~3초 → window_sec 2.0.

규칙 (step4 설계, 기준 문서 ref/02)
  - 확정 사람(detected): 창 안 프레임 중 30% 이상에서 conf >= person_conf
  - lying 확정: 창 안 프레임 중 lying_ratio(70%) 이상이 'conf >= person_conf 이고 lying'
    (사람이 안 잡힌 프레임은 lying 아님으로 셈). 그리고 관찰한 지 window_sec 가 지나야 함
    → 잠깐 숙이기·넘어질 듯한 동작, 막 보이기 시작한 순간은 확정되지 않음
  - 후보 누움(cand_lying_ratio): conf >= cand_conf(0.30) 기준 같은 비율. 확정은 아니지만 판단 정책이
    '다가가서 다시 보기'(능동 인지)를 고르는 근거 (2단계 판정: 후보 0.30 → 확정 0.55)
  - posture: lying 확정이면 lying, 아니면 창 안 다수결(standing/sitting), 근거 부족하면 unknown
  - activity: 최근 activity_sec 동안 사람이 계속 잡혔을 때, 창 앞·뒤 절반의 키포인트 중앙 위치 이동량
    (bbox 대각선으로 정규화)이 moving_thresh 미만이면 stationary (_activity 설명 참고). 로봇이 움직이는 중이면 의미 없음 → 로봇이 정지했을 때만 쓴다(Step 5)
  - observation_quality: unavailable(카메라 영상 없음·너무 어두움) / occluded(사람 후보는 있는데 키포인트 부족) / valid
  - too_dark (내부용, 12/13 설계 결정 3번): 창 안 영상 평균 밝기 중앙값 < dark_thresh → unavailable, detected None.
    어두워서 못 본 것을 '사람 없음(detected=false)'으로 보고하면 관제를 거짓으로 안심시킨다
  - detected: 관찰 불가면 None, 유효 관찰에서 미발견이면 False
  - others_near (내부용, 12/13 설계 결정 7번): 주 대상 곁에 다른 확정 사람이 있음. 창 안 사람 프레임의
    others_ratio(30%) 이상에서, 다른 사람 박스가 주 대상 박스와 겹치거나 near_ratio×대각선 안으로 가까움.
    영상 평면 기준이라 멀리 뒤에 선 사람도 겹쳐 보이면 '곁'으로 센다(한계). others_posture 는 곁 사람 자세 다수결
"""
import math
from collections import deque


# COCO 17 키포인트: 0 코, 1·2 눈, 3·4 귀, 5·6 어깨, 7·8 팔꿈치, 9·10 손목, 11·12 엉덩이, 13·14 무릎, 15·16 발목 (왼·오른)
IDENTITY = list(range(17))
MIRROR = [0, 2, 1, 4, 3, 6, 5, 8, 7, 10, 9, 12, 11, 14, 13, 16, 15]


def _box_gap(a, b):
    """두 박스 사이 빈 거리 (px). 겹치면 0."""
    dx = max(0.0, max(a[0], b[0]) - min(a[2], b[2]))
    dy = max(0.0, max(a[1], b[1]) - min(a[3], b[3]))
    return math.hypot(dx, dy)


class PostureTracker:
    def __init__(self, window_sec=2.0, lying_ratio=0.7, detect_ratio=0.3, person_conf=0.55, cand_conf=0.30,
                 min_kps=6, activity_sec=1.5, moving_thresh=0.05, stale_sec=2.0, min_frames=4,
                 min_diag_px=200.0, hfov=0.942, near_ratio=0.25, others_ratio=0.3, dark_thresh=35.0):
        self.window_sec = window_sec
        self.hfov = hfov                      # 카메라 수평 화각 (rad). 회전 보정에 씀
        self.lying_ratio = lying_ratio
        self.detect_ratio = detect_ratio
        self.person_conf = person_conf
        self.cand_conf = cand_conf
        self.min_kps = min_kps
        self.activity_sec = activity_sec
        self.moving_thresh = moving_thresh
        self.min_diag_px = min_diag_px
        self.stale_sec = stale_sec
        self.dark_thresh = dark_thresh        # 영상 평균 밝기(0~255) 중앙값이 이보다 낮으면 관찰 불가
        self.near_ratio = near_ratio
        self.others_ratio = others_ratio
        self.min_frames = min_frames          # 창 안 프레임이 이보다 적으면 확정하지 않음 (입력이 너무 느릴 때)
        self.frames = deque()
        self.first_t = None                   # reset 이후 첫 프레임 시각
        self.last_t = None

    def reset(self):
        """로봇이 움직여 시점이 바뀌었을 때 등, 누적을 버리고 새로 판단."""
        self.frames.clear()
        self.first_t = None

    def update(self, fr, t, cam_yaw=None):
        """fr: FrameResult 또는 같은 키를 가진 dict (conf, frame_posture, kps, kx, kc, box, face_ok, width).
        cam_yaw: 이 영상이 찍힐 때 로봇(카메라) 방향 (rad, 오도메트리). 주면 움직임 판정에서 카메라 회전을 뺀다."""
        g = fr.get if isinstance(fr, dict) else (lambda k, d=None: getattr(fr, k, d))
        self.frames.append({'t': t, 'conf': g('conf', 0.0) or 0.0, 'posture': g('frame_posture', 'unknown'),
                            'kps': g('kps', 0) or 0, 'kx': g('kx'), 'kc': g('kc'), 'box': g('box'),
                            'face_ok': bool(g('face_ok', False)), 'yaw': cam_yaw, 'width': g('width'),
                            'others': g('others') or [], 'brightness': g('brightness')})
        if self.first_t is None:
            self.first_t = t
        self.last_t = t
        keep = max(self.window_sec, self.activity_sec) + 0.5
        while self.frames and self.frames[0]['t'] < t - keep:
            self.frames.popleft()

    def observation(self, now_t, observed_at=None, kp_ok=0.5):
        out = {'detected': None, 'confidence': None, 'posture': 'unknown', 'activity': 'unknown',
               'observation_quality': 'unavailable', 'observed_at': None,
               # 아래는 인터페이스 밖 내부용 (상태기계·디버그)
               'candidate': False, 'lying_ratio': 0.0, 'cand_lying_ratio': 0.0, 'lying_confirmed': False,
               'face_ok': False, 'box': None, 'frames': 0, 'observed_sec': 0.0,
               'others_near': False, 'others_posture': None, 'too_dark': False, 'brightness': None}
        if self.last_t is None or now_t - self.last_t > self.stale_sec:
            return out                      # 카메라 영상이 끊김 → 관찰 불가
        win = [f for f in self.frames if f['t'] > self.last_t - self.window_sec]
        bs = sorted(f['brightness'] for f in win if f['brightness'] is not None)
        if bs:
            out['brightness'] = bs[len(bs) // 2]
            if out['brightness'] < self.dark_thresh:
                out.update(too_dark=True, observed_at=observed_at)
                return out                  # 너무 어두움 → 관찰 불가 (detected None)
        n = len(win)
        observed = self.last_t - self.first_t
        out.update(frames=n, observed_sec=round(observed, 2), observed_at=observed_at)
        dets = [f for f in win if f['conf'] >= self.person_conf]
        last = win[-1]
        out['candidate'] = any(f['conf'] >= self.cand_conf for f in win)
        lying = sum(1 for f in win if f['conf'] >= self.person_conf and f['posture'] == 'lying')
        cand_lying = sum(1 for f in win if f['conf'] >= self.cand_conf and f['posture'] == 'lying')
        out['lying_ratio'] = round(lying / n, 3)
        out['cand_lying_ratio'] = round(cand_lying / n, 3)
        # 관찰 시간이 창 길이에 못 미치면(막 보이기 시작) 확정 보류. 프레임 간격만큼은 봐 줌
        full = observed >= self.window_sec * 0.9 and n >= self.min_frames
        out['lying_confirmed'] = full and out['lying_ratio'] >= self.lying_ratio

        detected = len(dets) >= max(1, math.ceil(self.detect_ratio * n))
        if out['candidate'] and not detected and last['conf'] >= self.cand_conf and last['kps'] < self.min_kps:
            out['observation_quality'] = 'occluded'
        else:
            out['observation_quality'] = 'valid'
        out['detected'] = detected
        if not detected:
            return out
        out['confidence'] = round(sorted(f['conf'] for f in dets)[len(dets) // 2], 3)
        out['box'] = dets[-1]['box']
        out['face_ok'] = any(f['face_ok'] for f in dets[-3:])
        if out['lying_confirmed']:
            out['posture'] = 'lying'
        else:
            votes = {}
            for f in dets:
                if f['posture'] in ('standing', 'sitting'):
                    votes[f['posture']] = votes.get(f['posture'], 0) + 1
            if votes:
                best = max(votes, key=votes.get)
                if votes[best] >= len(dets) / 2:
                    out['posture'] = best
        out['activity'], out['activity_score'] = self._activity(kp_ok)
        out['others_near'], out['others_posture'] = self._others_near(dets)
        return out

    def _others_near(self, dets):
        """주 대상 곁에 다른 사람이 있었나 → (bool, 곁 사람 자세 다수결 또는 None)."""
        near_frames, postures = 0, {}
        for f in dets:
            b = f['box']
            if b is None:
                continue
            reach = self.near_ratio * math.hypot(b[2] - b[0], b[3] - b[1])
            near = [o for o in f['others'] if _box_gap(b, o['box']) <= reach]
            if near:
                near_frames += 1
                for o in near:
                    postures[o['posture']] = postures.get(o['posture'], 0) + 1
        if not dets or near_frames < self.others_ratio * len(dets):
            return False, None
        return True, max(postures, key=postures.get)

    @staticmethod
    def _median_points(frames, kp_ok, perm):
        """키포인트별 중앙 위치 {k: (x, y)} (perm 으로 라벨을 바꿔 읽음). 2장 이상에서 보인 점만."""
        out = {}
        for k in range(17):
            pts = [f['kx'][perm[k]] for f in frames if f['kc'][perm[k]] >= kp_ok]
            if len(pts) >= 2:
                xs = sorted(p[0] for p in pts)
                ys = sorted(p[1] for p in pts)
                out[k] = (xs[len(xs) // 2], ys[len(ys) // 2])
        return out

    def _activity(self, kp_ok):
        """창(activity_sec)을 앞·뒤 절반으로 나눠, 키포인트별 '중앙 위치'가 얼마나 옮겨졌는지 본다.

        이웃 프레임끼리 비교하면 키포인트 추정 떨림(정지 장면에서도 프레임마다 2~10px)이 그대로 '움직임'이 되고,
        프레임이 빠를수록 더 심해진다(12/12 Gazebo: 정지 마네킹 대각선 장면이 계속 moving).
        절반씩 중앙값을 쓰면 떨림은 상쇄되고 실제 자세 변화만 남는다.
        이동량 = 키포인트 이동 거리의 중앙값 / bbox 대각선 → moving_thresh(0.05) 이상이면 moving.
        한계: 중앙값이라 팔 하나만 움직이는 정도는 못 잡는다(몸 전체·여러 부위 움직임만).
        옆모습에서 모델이 좌우 라벨을 바꿔 붙이는 경우가 있어, 좌우를 바꿔 짝지은 쪽과 비교해 작은 값을 쓴다.
        카메라 회전 보정: 프레임마다 cam_yaw 가 있으면 마지막 프레임 방향 기준으로 키포인트 x 를 되돌린다.
        (12/12 Gazebo: 정지 명령 뒤에도 로봇이 0.02~0.05rad/s 로 5초 넘게 돌아 정지 마네킹이 moving → 오판 dismiss)
        → (activity, score). score 는 진단용 이동량 (None = 판단 불가)
        """
        seq = [f for f in self.frames if f['t'] > self.last_t - self.activity_sec]
        if self.last_t - self.first_t < self.activity_sec * 0.9 or len(seq) < 4 or \
                any(f['conf'] < self.cand_conf or f['kx'] is None for f in seq):
            return 'unknown', None          # 창 전체에서 연속으로 잡혀야 판단
        seq = self._yaw_compensated(seq)
        h = len(seq) // 2
        a = self._median_points(seq[:h], kp_ok, IDENTITY)
        diags = sorted(math.hypot(f['box'][2] - f['box'][0], f['box'][3] - f['box'][1]) for f in seq)
        # 멀리 있어 박스가 작으면 같은 픽셀 떨림이 비율로는 커진다 → 대각선을 최소 min_diag_px 로 본다
        diag = max(diags[len(diags) // 2], self.min_diag_px)
        best = None
        for perm in (IDENTITY, MIRROR):
            b = self._median_points(seq[h:], kp_ok, perm)
            d = sorted(math.hypot(b[k][0] - a[k][0], b[k][1] - a[k][1]) for k in a if k in b)
            if len(d) >= 3:
                v = d[len(d) // 2] / diag
                best = v if best is None else min(best, v)
        if best is None:
            return 'unknown', None
        return ('stationary' if best < self.moving_thresh else 'moving'), round(best, 4)

    def _yaw_compensated(self, seq):
        """카메라가 돈 만큼 키포인트 x 를 되돌린 프레임 복사본. yaw·영상 폭이 없는 프레임이 있으면 그대로.
        로봇이 왼쪽(yaw+)으로 돌면 세상은 화면 오른쪽으로 밀린다: 각도 φ_i = φ_ref + (yaw_i − yaw_ref)
        → 기준 프레임 좌표 x = cx + f·tan(atan((x_i − cx)/f) − (yaw_i − yaw_ref)). 세로(y)는 회전과 무관하다고 본다.
        """
        if any(f['yaw'] is None or not f['width'] for f in seq):
            return seq
        ref = seq[-1]['yaw']
        out = []
        for f in seq:
            d = math.atan2(math.sin(f['yaw'] - ref), math.cos(f['yaw'] - ref))
            if abs(d) < 1e-6:
                out.append(f)
                continue
            cx = f['width'] / 2.0
            fl = cx / math.tan(self.hfov / 2.0)
            kx = [[cx + fl * math.tan(math.atan((p[0] - cx) / fl) - d), p[1]] for p in f['kx']]
            out.append(dict(f, kx=kx))
        return out

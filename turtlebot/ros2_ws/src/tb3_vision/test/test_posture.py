import numpy as np
import pytest

from tb3_vision.posture import PostureTracker

cv2 = pytest.importorskip('cv2')
from tb3_vision.pose_core import classify, unrotate  # noqa: E402

# 키포인트 17개 만들기: 이름 → (x, y). 지정 안 한 점은 conf 0
IDX = {'nose': 0, 'leye': 1, 'reye': 2, 'lear': 3, 'rear': 4, 'lsho': 5, 'rsho': 6,
       'lhip': 11, 'rhip': 12, 'lkne': 13, 'rkne': 14}


def kp(**pts):
    kx = np.zeros((17, 2))
    kc = np.zeros(17)
    for name, (x, y) in pts.items():
        kx[IDX[name]] = (x, y)
        kc[IDX[name]] = 0.9
    return kc, kx


STAND = kp(nose=(100, 20), leye=(95, 15), lear=(90, 18), lsho=(90, 50), rsho=(110, 50),
           lhip=(92, 120), rhip=(108, 120), lkne=(92, 180), rkne=(108, 180))
SIT = kp(lsho=(90, 50), rsho=(110, 50), lhip=(92, 120), rhip=(108, 120), lkne=(150, 125), rkne=(165, 128))
LIE = kp(nose=(20, 100), lsho=(50, 90), rsho=(50, 110), lhip=(120, 92), rhip=(120, 108))


def test_classify_standing_sitting_lying():
    assert classify(*STAND, box=(80, 10, 120, 240))[0] == 'standing'
    assert classify(*SIT, box=(80, 40, 170, 140))[0] == 'sitting'
    assert classify(*LIE, box=(10, 80, 200, 120))[0] == 'lying'


def test_classify_bending_is_unknown():
    bend = kp(lsho=(145, 70), rsho=(149, 74), lhip=(92, 120), rhip=(108, 120))   # 몸통 중심선 약 46°
    assert classify(*bend, box=(80, 60, 140, 200))[0] == 'unknown'


def test_waist_bend_is_not_lying():
    # 옆모습 허리 굽힘 (12/12 웹캠 실측): 몸통 수평, 허벅지 세로로 무릎이 엉덩이 아래
    bend = kp(lsho=(200, 80), rsho=(205, 82), lhip=(100, 100), rhip=(104, 102), lkne=(108, 180), rkne=(112, 182))
    assert classify(*bend, box=(80, 60, 230, 260))[0] == 'unknown'


def test_lying_with_knees_up_is_still_lying():
    # 등 대고 누워 무릎 세움: 허벅지는 세로지만 무릎이 엉덩이보다 '위'
    knees_up = kp(lsho=(40, 150), rsho=(42, 152), lhip=(120, 150), rhip=(122, 152), lkne=(135, 90), rkne=(137, 92))
    assert classify(*knees_up, box=(20, 80, 200, 170))[0] == 'lying'


def test_classify_aspect_fallback_when_no_torso():
    kc, kx = kp(nose=(20, 100))
    assert classify(kc, kx, box=(0, 80, 200, 120))[0] == 'lying'      # W/H 5 > 1.25
    assert classify(kc, kx, box=(0, 0, 50, 200))[0] == 'unknown'


def test_wide_box_upright_torso_is_not_standing():
    # 발이 카메라 쪽으로 누운 사람: 몸통은 세로로 보이지만 박스가 넓음 (실측 W/H 0.94)
    feet = kp(lsho=(90, 50), rsho=(110, 50), lhip=(92, 120), rhip=(108, 120), lkne=(92, 150), rkne=(108, 150))
    assert classify(*feet, box=(40, 40, 170, 180))[0] == 'unknown'      # W/H 0.93
    assert classify(*feet, box=(80, 10, 120, 240))[0] == 'standing'     # W/H 0.17


def test_no_legs_visible_is_unknown_not_standing():
    # 앉았는데 무릎이 화면 밖·가려짐 (12/12 웹캠 오판 사례): 몸통만 세로
    upper = kp(nose=(100, 20), lsho=(90, 50), rsho=(110, 50), lhip=(92, 120), rhip=(108, 120))
    assert classify(*upper, box=(80, 10, 120, 125))[0] == 'unknown'


def test_face_ok():
    assert classify(*STAND, box=(80, 10, 120, 240))[4] is True
    assert classify(*SIT, box=(80, 40, 170, 140))[4] is False


def test_unrotate_roundtrip():
    W, H = 640, 480
    img = np.zeros((H, W), np.uint8)
    img[100, 500] = 255                                           # 원본 (x=500, y=100)
    for variant, code in (('cw', cv2.ROTATE_90_CLOCKWISE), ('ccw', cv2.ROTATE_90_COUNTERCLOCKWISE)):
        r = cv2.rotate(img, code)
        y, x = np.argwhere(r == 255)[0]
        back = unrotate(np.array([[x, y]], float), variant, W, H)[0]
        assert np.allclose(back, (500, 100), atol=1), (variant, back)


# ---------------------------------------------------------------- 시간 누적 (창 = 초)
def frame(conf, posture, box=(0, 0, 100, 200), kxy=None, kps=10):
    kc = [0.9] * 17
    kx = kxy if kxy is not None else [[10.0 * i, 5.0 * i] for i in range(17)]
    return {'conf': conf, 'frame_posture': posture, 'kps': kps, 'kc': kc, 'kx': kx, 'box': box, 'face_ok': True}


def feed(tr, frames, fps=5, t0=0.0):
    t = t0
    for f in frames:
        tr.update(f, t)
        t += 1.0 / fps
    return t - 1.0 / fps


def seq(fps, *parts):
    """parts: (초, conf, posture) → 해당 fps 의 프레임 리스트"""
    out = []
    for sec, conf, posture in parts:
        out += [frame(conf, posture)] * int(round(sec * fps))
    return out


def ever_confirmed(tr, frames, fps):
    t, hit = 0.0, False
    for f in frames:
        tr.update(f, t)
        hit = hit or tr.observation(t)['lying_confirmed']
        t += 1.0 / fps
    return hit


def test_unavailable_when_no_frames_or_stale():
    tr = PostureTracker()
    o = tr.observation(0.0)
    assert o['detected'] is None and o['observation_quality'] == 'unavailable'
    t = feed(tr, [frame(0.9, 'standing')])
    assert tr.observation(t + 5.0)['observation_quality'] == 'unavailable'


def test_empty_scene_is_valid_not_detected():
    tr = PostureTracker()
    t = feed(tr, [frame(0.0, 'unknown', box=None, kps=0)] * 12)
    o = tr.observation(t)
    assert o['detected'] is False and o['observation_quality'] == 'valid'


@pytest.mark.parametrize('fps', [5, 10, 14])
def test_lying_confirmed_only_after_window(fps):
    tr = PostureTracker(window_sec=2.0)
    t = feed(tr, seq(fps, (1.5, 0.8, 'lying')), fps)
    assert not tr.observation(t)['lying_confirmed']          # 아직 2초 안 됨
    t = feed(tr, seq(fps, (1.0, 0.8, 'lying')), fps, t0=t + 1.0 / fps)
    o = tr.observation(t)
    assert o['lying_confirmed'] and o['posture'] == 'lying' and o['detected'] is True


@pytest.mark.parametrize('fps', [5, 10, 14])
def test_lying_needs_70_percent(fps):
    # 2초 창 중 60% 만 누움 → 확정 안 됨
    tr = PostureTracker(window_sec=2.0)
    frames = seq(fps, (2.0, 0.9, 'standing'), (0.8, 0.9, 'standing'), (1.2, 0.9, 'lying'))
    assert not ever_confirmed(tr, frames, fps)


@pytest.mark.parametrize('fps', [5, 10, 14])
def test_one_second_bend_never_confirmed(fps):
    # 서 있다가 1초 허리 굽힘(프레임상 누움) 후 다시 섬. 프레임 12장 창이면 14fps 에서 확정되던 경우
    frames = seq(fps, (2.0, 0.9, 'standing'), (1.0, 0.9, 'lying'), (2.0, 0.9, 'standing'))
    assert not ever_confirmed(PostureTracker(window_sec=2.0), frames, fps)


def test_brief_bend_posture_stays_standing():
    tr = PostureTracker()
    t = feed(tr, seq(10, (1.2, 0.9, 'standing'), (0.6, 0.9, 'lying'), (0.4, 0.9, 'standing')), 10)
    o = tr.observation(t)
    assert not o['lying_confirmed'] and o['posture'] == 'standing'


def test_candidate_lying_not_confirmed():
    tr = PostureTracker()
    t = feed(tr, seq(5, (3.0, 0.40, 'lying')))              # 후보 conf 만
    o = tr.observation(t)
    assert o['detected'] is False and o['candidate'] and o['cand_lying_ratio'] == 1.0
    assert not o['lying_confirmed']


def test_reset_restarts_window():
    tr = PostureTracker()
    t = feed(tr, seq(5, (3.0, 0.9, 'lying')))
    assert tr.observation(t)['lying_confirmed']
    tr.reset()                                               # 로봇이 움직여 시점이 바뀜
    t = feed(tr, seq(5, (0.6, 0.9, 'lying')), t0=t + 0.2)
    assert not tr.observation(t)['lying_confirmed']


def test_occluded():
    tr = PostureTracker()
    t = feed(tr, [frame(0.40, 'unknown', kps=3)] * 12)
    assert tr.observation(t)['observation_quality'] == 'occluded'


@pytest.mark.parametrize('fps', [5, 14])
def test_activity_stationary_vs_moving(fps):
    tr = PostureTracker(activity_sec=1.5)
    t = feed(tr, [frame(0.9, 'lying')] * (2 * fps), fps)
    assert tr.observation(t)['activity'] == 'stationary'
    tr = PostureTracker(activity_sec=1.5)
    step = 15 * 5 / fps                      # 초당 같은 속도로 이동
    frames = [frame(0.9, 'standing', kxy=[[10.0 * k + step * i, 5.0 * k] for k in range(17)])
              for i in range(2 * fps)]
    t = feed(tr, frames, fps)
    assert tr.observation(t)['activity'] == 'moving'


def test_activity_ignores_left_right_label_swap():
    # 정지한 사람인데 모델이 매 프레임 좌우 라벨을 바꿈 (12/12 Gazebo 대각선 누움에서 '움직임' 오판)
    from tb3_vision.posture import MIRROR
    base = [[100.0 + 20 * k, 200.0 + (15 if k % 2 else -15)] for k in range(17)]
    swapped = [base[MIRROR[k]] for k in range(17)]
    tr = PostureTracker(activity_sec=1.5)
    frames = [frame(0.9, 'lying', box=(80, 150, 450, 260), kxy=base if i % 2 else swapped) for i in range(10)]
    t = feed(tr, frames, 5)
    assert tr.observation(t)['activity'] == 'stationary'


@pytest.mark.parametrize('fps', [5, 14])
def test_activity_ignores_keypoint_jitter(fps):
    # 정지한 사람인데 키포인트가 프레임마다 ±6px 떨림 (12/12 Gazebo 대각선 장면, bbox 대각선 약 185px)
    import random
    rnd = random.Random(1)
    base = [[100.0 + 8 * k, 200.0 + 3 * k] for k in range(17)]
    frames = [frame(0.9, 'lying', box=(90, 190, 250, 280),
                    kxy=[[x + rnd.uniform(-6, 6), y + rnd.uniform(-6, 6)] for x, y in base]) for _ in range(3 * fps)]
    tr = PostureTracker(activity_sec=1.5)
    t = feed(tr, frames, fps)
    assert tr.observation(t)['activity'] == 'stationary'


def test_activity_small_far_box_jitter_is_stationary():
    # 1.6m 밖 작은 사람(박스 대각선 약 80px), 키포인트 ±4px 떨림
    import random
    rnd = random.Random(2)
    base = [[300.0 + 4 * k, 250.0 + 1 * k] for k in range(17)]
    frames = [frame(0.8, 'lying', box=(295, 240, 370, 270),
                    kxy=[[x + rnd.uniform(-4, 4), y + rnd.uniform(-4, 4)] for x, y in base]) for _ in range(15)]
    tr = PostureTracker(activity_sec=1.5)
    t = feed(tr, frames, 7)
    assert tr.observation(t)['activity'] == 'stationary'



def _rotating_frames(yaw_rate, fps=5, sec=3.0, hfov=0.942, W=640):
    """정지한 사람을 도는 카메라로 찍은 프레임 (로봇 yaw 가 yaw_rate 로 증가 → 사람이 화면 오른쪽으로 밀림)"""
    import math
    cx, fl = W / 2, (W / 2) / math.tan(hfov / 2)
    base = [[250.0 + 8 * k, 300.0 + 2 * k] for k in range(17)]
    out = []
    for i in range(int(sec * fps)):
        yaw = yaw_rate * i / fps
        kx = [[cx + fl * math.tan(math.atan((x - cx) / fl) + yaw), y] for x, y in base]
        f = frame(0.9, 'lying', box=(240, 290, 400, 340), kxy=kx)
        f['width'] = W
        out.append((f, yaw))
    return out


def test_activity_compensates_camera_rotation():
    # 12/12 Gazebo: 정지 뒤에도 로봇이 0.05rad/s 로 돌아 정지 마네킹이 moving → 회전을 빼면 stationary
    fr = _rotating_frames(0.05)
    tr = PostureTracker(activity_sec=1.5)
    t = 0.0
    for f, _ in fr:
        tr.update(f, t)
        t += 0.2
    assert tr.observation(t - 0.2)['activity'] == 'moving'          # 보정 없으면 오판
    tr = PostureTracker(activity_sec=1.5)
    t = 0.0
    for f, yaw in fr:
        tr.update(f, t, cam_yaw=yaw)
        t += 0.2
    o = tr.observation(t - 0.2)
    assert o['activity'] == 'stationary' and o['activity_score'] < 0.01


def test_activity_real_motion_survives_compensation():
    # 카메라는 돌고 사람도 실제로 움직임 → 보정 후에도 moving
    fr = _rotating_frames(0.05)
    tr = PostureTracker(activity_sec=1.5)
    t = 0.0
    for i, (f, yaw) in enumerate(fr):
        f = dict(f, kx=[[x + 15 * i, y] for x, y in f['kx']])
        tr.update(f, t, cam_yaw=yaw)
        t += 0.2
    assert tr.observation(t - 0.2)['activity'] == 'moving'


# ---------------------------------------------------------------- 여러 사람 (12/13 설계 결정 7번)
def test_select_prefers_lying_candidate_over_confident_standing():
    from tb3_vision.pose_core import select_people
    stand = {'conf': 0.92, 'box': [300, 50, 360, 300], 'posture': 'standing'}
    lie = {'conf': 0.42, 'box': [100, 300, 280, 360], 'posture': 'lying'}
    main, others = select_people([stand, lie])
    assert main is lie and others == [stand]


def test_select_dedups_same_person_from_rotations():
    from tb3_vision.pose_core import select_people
    a = {'conf': 0.81, 'box': [100, 300, 280, 360], 'posture': 'lying'}       # 회전 영상에서 찾음
    b = {'conf': 0.35, 'box': [105, 302, 282, 362], 'posture': 'lying'}       # 원본에서 같은 사람
    main, others = select_people([b, a])
    assert main is a and others == []


def test_select_without_lying_keeps_highest_conf_and_drops_weak_others():
    from tb3_vision.pose_core import select_people
    s1 = {'conf': 0.9, 'box': [0, 0, 50, 200], 'posture': 'standing'}
    s2 = {'conf': 0.4, 'box': [300, 0, 350, 200], 'posture': 'sitting'}       # 확정 미만 → others 아님
    main, others = select_people([s2, s1])
    assert main is s1 and others == []
    assert select_people([]) == (None, [])


def test_others_near_when_someone_beside_lying_person():
    tr = PostureTracker()
    lie_box = (100, 300, 280, 360)
    child = {'conf': 0.85, 'box': [250, 200, 320, 350], 'posture': 'sitting'}   # 누운 사람 박스와 겹침
    far = {'conf': 0.9, 'box': [560, 20, 620, 250], 'posture': 'standing'}      # 멀리 선 사람
    t = 0.0
    for _ in range(15):
        f = frame(0.8, 'lying', box=lie_box)
        f['others'] = [child]
        tr.update(f, t)
        t += 0.2
    o = tr.observation(t - 0.2)
    assert o['others_near'] is True and o['others_posture'] == 'sitting'

    tr = PostureTracker()
    t = 0.0
    for _ in range(15):
        f = frame(0.8, 'lying', box=lie_box)
        f['others'] = [far]
        tr.update(f, t)
        t += 0.2
    o = tr.observation(t - 0.2)
    assert o['others_near'] is False and o['others_posture'] is None


def test_too_dark_is_unavailable_not_absent():
    from tb3_vision.posture import PostureTracker
    tr = PostureTracker(window_sec=2.0, dark_thresh=35.0)
    t = 0.0
    for _ in range(12):
        tr.update({'conf': 0.0, 'frame_posture': None, 'kps': 0, 'box': None, 'brightness': 12.0}, t)
        t += 0.2
    o = tr.observation(t - 0.2)
    assert o['too_dark'] and o['detected'] is None and o['observation_quality'] == 'unavailable'
    for _ in range(12):
        tr.update({'conf': 0.0, 'frame_posture': None, 'kps': 0, 'box': None, 'brightness': 120.0}, t)
        t += 0.2
    o = tr.observation(t - 0.2)
    assert not o['too_dark'] and o['detected'] is False and o['observation_quality'] == 'valid'

"""카메라 장착 각도(yaw, pitch) 보정: 알려진 바닥 점·마커를 영상에 찍었다가 되돌려 본다."""
import math

import cv2
import numpy as np
import pytest

from tb3_core.aruco import ArucoConfig, ArucoHomeDetector, pinhole_matrix, render_marker_image
from tb3_core.geometry import GroundProjector

X, Y, Z, HFOV, YAW, PITCH = 0.081, -0.020, 0.106, 1.115, -0.0622, -0.0164


def _to_cam(p):
    """로봇 좌표 → 카메라 (오른쪽, 아래, 앞)."""
    cy, sy, cp, sp = math.cos(YAW), math.sin(YAW), math.cos(PITCH), math.sin(PITCH)
    R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    f, left, up = R.T @ (np.asarray(p, float) - [X, Y, Z])
    return np.array([-left, -up, f])


def _pixel(p):
    q = pinhole_matrix(640, 480, HFOV) @ _to_cam(p)
    return q[:2] / q[2]


@pytest.mark.parametrize('x,y', [(0.7, 0.0), (1.0, 0.3), (2.0, -0.5), (2.0, 0.8)])
def test_ground_point_with_tilted_camera(x, y):
    g = GroundProjector(Z, X, Y, HFOV, yaw=YAW, pitch=PITCH)
    assert g.project(*_pixel((x, y, 0.0)), 640, 480, (0.0, 0.0, 0.0)) == pytest.approx((x, y), abs=1e-6)


def test_marker_with_tilted_camera():
    h, c = 0.04, np.array([0.60, 0.05, 0.12])
    quad = np.float32([_pixel(c + [0, dy, dz]) for dy, dz in ((h, h), (-h, h), (-h, -h), (h, -h))])
    src = np.float32([[100, 100], [500, 100], [500, 500], [100, 500]]) - 0.5
    img = cv2.warpPerspective(render_marker_image(), cv2.getPerspectiveTransform(src, quad), (640, 480),
                              flags=cv2.INTER_AREA, borderValue=255)
    obs = ArucoHomeDetector(ArucoConfig(cam_x=X, cam_y=Y, hfov=HFOV, cam_yaw=YAW, cam_pitch=PITCH)).detect(img)
    assert obs is not None
    assert obs.forward_m == pytest.approx(0.60, abs=0.015) and obs.left_m == pytest.approx(0.05, abs=0.006)
    assert abs(obs.normal_yaw_rad) < math.radians(6)      # 벽을 정면으로 봄 → 0 근처

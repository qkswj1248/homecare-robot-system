"""HOME 벽면 ArUco 마커 검출기(tb3_core.aruco) 단위 테스트 (합성 원근 투영 영상)."""
from __future__ import annotations

import math

import cv2
import numpy as np
import pytest

from tb3_core.aruco import ArucoConfig, ArucoHomeDetector, pinhole_matrix, render_marker_image
from tb3_core.dock import marker_lateral_offset


def _synthetic_view(
    *,
    robot_lat: float,
    robot_dist_from_wall: float,
    robot_turn_ccw: float = 0.0,
    marker_id: int = 0,
    cfg: ArucoConfig = ArucoConfig(),
    w: int = 640,
    h: int = 480,
) -> np.ndarray:
    """벽 위 마커(원점, 법선 -Y_w)를 로봇 위치(X_w = -robot_lat, Y_w = -robot_dist_from_wall,
    yaw = 90° + robot_turn_ccw)의 Waffle 편심 카메라에서 찍은 640x480 합성 영상을 만든다."""
    tex = render_marker_image(marker_id=marker_id, marker_px=400, border_px=100)  # 12cm 판 안 8cm 마커
    plate_half = cfg.marker_size * 1.5 / 2.0  # 0.08 * 1.5 = 0.12m 판

    # 마커 판 4코너의 월드 좌표 (Y_w = 0 벽면, 로봇이 +Y_w 를 바라볼 때 좌=-X_w, 우=+X_w, 상=+Z_w)
    plate_world = np.array(
        [
            [-plate_half, 0.0, plate_half],   # 좌상
            [plate_half, 0.0, plate_half],    # 우상
            [plate_half, 0.0, -plate_half],   # 우하
            [-plate_half, 0.0, -plate_half],  # 좌하
        ],
        dtype=np.float64,
    )

    ryaw = math.pi / 2.0 + robot_turn_ccw
    rx = -robot_lat
    ry = -robot_dist_from_wall
    # 카메라 광학 중심 월드 좌표 (base_footprint 에서 전방 cam_x, 좌측 cam_y)
    cx_w = rx + cfg.cam_x * math.cos(ryaw) - cfg.cam_y * math.sin(ryaw)
    cy_w = ry + cfg.cam_x * math.sin(ryaw) + cfg.cam_y * math.cos(ryaw)
    cz_w = 0.0

    # 카메라 광학 축: +Z_c = 로봇 전방, +X_c = 로봇 우측, +Y_c = 아래(-Z_w)
    fwd = np.array([math.cos(ryaw), math.sin(ryaw), 0.0])
    right = np.array([math.sin(ryaw), -math.cos(ryaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    cam_pos = np.array([cx_w, cy_w, cz_w])

    K = pinhole_matrix(w, h, cfg.hfov)
    dst_pts = []
    for pw in plate_world:
        rel = pw - cam_pos
        xc = float(np.dot(rel, right))
        yc = float(np.dot(rel, down))
        zc = float(np.dot(rel, fwd))
        u = K[0, 0] * (xc / zc) + K[0, 2]
        v = K[1, 1] * (yc / zc) + K[1, 2]
        dst_pts.append([u, v])

    th, tw = tex.shape[:2]
    src_pts = np.array([[0, 0], [tw - 1, 0], [tw - 1, th - 1], [0, th - 1]], dtype=np.float32)
    H = cv2.getPerspectiveTransform(src_pts, np.array(dst_pts, dtype=np.float32))
    img = cv2.warpPerspective(tex, H, (w, h), borderMode=cv2.BORDER_CONSTANT, borderValue=220)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def test_centered_robot_compensates_waffle_camera_offset():
    """로봇 몸통이 마커 중심선 위(lat=0)에 있으면 카메라가 우측 4.7cm 편심이어도 left_m ≈ 0, bearing ≈ 0 이다."""
    cfg = ArucoConfig()
    det = ArucoHomeDetector(cfg)
    img = _synthetic_view(robot_lat=0.0, robot_dist_from_wall=0.50, cfg=cfg)
    obs = det.detect(img)
    assert obs is not None
    assert obs.marker_id == 0
    assert obs.forward_m == pytest.approx(0.50, abs=0.015)
    assert obs.left_m == pytest.approx(0.0, abs=0.005)
    assert obs.bearing_rad == pytest.approx(0.0, abs=0.01)


def test_lateral_shift_and_rotated_pose_recovery():
    """로봇이 좌·우로 치우치고 회전해 있어도 forward_m, left_m 및 중심선 옆 오차(lat)를 정확히 복원한다."""
    cfg = ArucoConfig()
    det = ArucoHomeDetector(cfg)

    # 1) 로봇이 중심선 왼쪽으로 +0.10m 치우침 → 마커는 로봇 기준 오른쪽(left_m ≈ -0.10m)에 보임
    obs_l = det.detect(_synthetic_view(robot_lat=0.10, robot_dist_from_wall=0.55, cfg=cfg))
    assert obs_l is not None
    assert obs_l.left_m == pytest.approx(-0.10, abs=0.008)
    assert obs_l.bearing_rad < 0.0  # 마커를 보려면 우회전(-) 필요
    assert marker_lateral_offset(obs_l.forward_m, obs_l.left_m, 0.0) == pytest.approx(0.10, abs=0.008)

    # 2) 로봇이 오른쪽으로 -0.09m 치우치고 왼쪽(+12°)으로 돌아간 복합 자세
    turn = math.radians(12.0)
    obs_mix = det.detect(_synthetic_view(robot_lat=-0.09, robot_dist_from_wall=0.50, robot_turn_ccw=turn, cfg=cfg))
    assert obs_mix is not None
    lat_est = marker_lateral_offset(obs_mix.forward_m, obs_mix.left_m, -turn)
    assert lat_est == pytest.approx(-0.09, abs=0.015)


def test_wrong_marker_id_or_empty_image_returns_none():
    """다른 ID 의 마커나 빈 영상에서는 None 을 반환한다."""
    det = ArucoHomeDetector(ArucoConfig(marker_id=0))
    assert det.detect(np.full((480, 640, 3), 200, dtype=np.uint8)) is None
    assert det.detect(_synthetic_view(robot_lat=0.0, robot_dist_from_wall=0.50, marker_id=7)) is None

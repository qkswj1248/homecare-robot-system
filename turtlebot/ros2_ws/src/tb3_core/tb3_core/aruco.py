"""HOME 벽면 ArUco 마커 검출 및 로봇(base_footprint) 기준 상대 위치 계산 (ROS 무관 순수 파이썬).

평평한 벽면에 부착된 단일 ArUco 마커(기본 DICT_4X4_50, ID=0, 검은 정사각형 한 변 8cm)를 카메라 영상에서
검출하고, Waffle 카메라 편심(cam_x=+0.069m, cam_y=-0.047m)을 보정한 base_footprint 기준 좌표를 돌려준다:
    - forward_m   : base_footprint 에서 마커 중심까지 전방(+x) 거리 (m)
    - left_m      : base_footprint 에서 마커 중심까지 좌측(+y) 거리 (m, 0 이면 몸통 정중앙이 마커를 향함)
    - bearing_rad : 몸통 중심에서 마커 중심을 바라보는 각도 오차 atan2(left_m, forward_m) (+ 좌회전)
    - normal_yaw_rad : solvePnP 법선 기준 벽 수직 방향 오차 (참고·폴백용, 평면 정면 근처에서는 라이다 벽 각도가 더 안정적)
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class ArucoConfig:
    """HOME ArUco 마커 및 카메라 장착 위치 설정."""

    marker_id: int = 0
    marker_size: float = 0.08     # 검은 마커 외곽 정사각형 한 변 길이 (m)
    cam_x: float = 0.069          # base_footprint 기준 카메라 전방 위치 (m)
    cam_y: float = -0.047         # base_footprint 기준 카메라 좌측 위치 (m, Waffle 은 오른쪽 4.7cm)
    hfov: float = 0.942           # CameraInfo 미수신 시 사용할 수평 화각 (rad, 약 54°)
    cam_yaw: float = 0.0          # 카메라 좌우 틀어짐 (rad, + 왼쪽)
    cam_pitch: float = 0.0        # 카메라 기울기 (rad, + 아래)


@dataclass(frozen=True)
class ArucoObservation:
    """검출된 HOME ArUco 마커의 base_footprint 기준 관측값."""

    marker_id: int
    forward_m: float
    left_m: float
    bearing_rad: float
    normal_yaw_rad: float
    pixel_size: float


def pinhole_matrix(width: int, height: int, hfov: float) -> np.ndarray:
    """영상 해상도와 수평 화각으로 기본 카메라 내부 파라미터 행렬 K(3x3)를 만든다."""
    f = (width / 2.0) / math.tan(hfov / 2.0)
    return np.array(
        [[f, 0.0, width / 2.0], [0.0, f, height / 2.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


def render_marker_image(marker_id: int = 0, marker_px: int = 400, border_px: int = 100) -> np.ndarray:
    """흰 여백(border_px)을 포함한 정사각형 ArUco(DICT_4X4_50) 흑백 이미지를 생성한다.

    기본값(marker_px=400, border_px=100 → 전체 600px)은 12cm 판 안에 8cm 마커(비율 2/3)를 만든다.
    """
    aruco = cv2.aruco
    dictionary = (
        aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        if hasattr(aruco, 'getPredefinedDictionary')
        else aruco.Dictionary_get(aruco.DICT_4X4_50)
    )
    if hasattr(aruco, 'generateImageMarker'):
        inner = aruco.generateImageMarker(dictionary, int(marker_id), int(marker_px))
    else:
        inner = aruco.drawMarker(dictionary, int(marker_id), int(marker_px))
    total = int(marker_px) + 2 * int(border_px)
    canvas = np.full((total, total), 255, dtype=np.uint8)
    canvas[border_px:border_px + marker_px, border_px:border_px + marker_px] = inner
    return canvas


class ArucoHomeDetector:
    """단일 HOME ArUco 마커 검출기 (OpenCV 4.5 ~ 5.x 호환)."""

    def __init__(self, cfg: ArucoConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else ArucoConfig()
        aruco = cv2.aruco
        self._dict = (
            aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
            if hasattr(aruco, 'getPredefinedDictionary')
            else aruco.Dictionary_get(aruco.DICT_4X4_50)
        )
        params = (
            aruco.DetectorParameters()
            if hasattr(aruco, 'DetectorParameters')
            else aruco.DetectorParameters_create()
        )
        self._detector = aruco.ArucoDetector(self._dict, params) if hasattr(aruco, 'ArucoDetector') else None
        self._params = params
        h = self.cfg.marker_size / 2.0
        # OpenCV ArUco 표준 코너 순서: 좌상, 우상, 우하, 좌하 (+X 우측, +Y 위, +Z 마커 앞쪽 법선)
        self._obj_pts = np.array(
            [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
            dtype=np.float64,
        )

    def _detect_raw(self, gray: np.ndarray):
        if self._detector is not None:
            return self._detector.detectMarkers(gray)
        return cv2.aruco.detectMarkers(gray, self._dict, parameters=self._params)

    def detect(
        self,
        image: np.ndarray,
        camera_matrix: np.ndarray | None = None,
        dist_coeffs: np.ndarray | None = None,
    ) -> ArucoObservation | None:
        """BGR 또는 흑백 영상에서 설정된 marker_id 를 찾아 ArucoObservation 을 반환한다. 없으면 None."""
        if image is None or image.size == 0:
            return None
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
        corners_list, ids, _ = self._detect_raw(gray)
        if ids is None or len(ids) == 0:
            return None

        best_pts = None
        best_px = -1.0
        for corners, mid in zip(corners_list, ids.flatten()):
            if int(mid) != self.cfg.marker_id:
                continue
            pts = np.asarray(corners, dtype=np.float64).reshape(4, 2)
            edges = [float(np.linalg.norm(pts[(i + 1) % 4] - pts[i])) for i in range(4)]
            px = sum(edges) / 4.0
            if px > best_px:
                best_px = px
                best_pts = pts
        if best_pts is None or best_px < 6.0:
            return None

        h_img, w_img = gray.shape[:2]
        K = (
            np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
            if camera_matrix is not None
            else pinhole_matrix(w_img, h_img, self.cfg.hfov)
        )
        dist = (
            np.asarray(dist_coeffs, dtype=np.float64)
            if dist_coeffs is not None
            else np.zeros((4, 1), dtype=np.float64)
        )
        flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
        ok, rvec, tvec = cv2.solvePnP(self._obj_pts, best_pts, K, dist, flags=flag)
        if not ok:
            return None
        xc, yc, zc = (float(v) for v in tvec.reshape(3))
        if not math.isfinite(zc) or zc <= 0.03:
            return None

        R, _ = cv2.Rodrigues(rvec)
        nx, nz = float(R[0, 2]), float(R[2, 2])
        if nz > 0.0:  # 평면 모호성으로 법선이 벽 안쪽을 가리키면 반전
            nx, nz = -nx, -nz
        yaw, pitch = self.cfg.cam_yaw, self.cfg.cam_pitch
        normal_yaw = math.atan2(nx, -nz) + yaw

        fwd = math.cos(pitch) * zc - math.sin(pitch) * yc      # 카메라 기울기·틀어짐을 빼고 로봇 좌표로
        bx = self.cfg.cam_x + math.cos(yaw) * fwd + math.sin(yaw) * xc
        by = self.cfg.cam_y + math.sin(yaw) * fwd - math.cos(yaw) * xc
        bearing = math.atan2(by, bx)
        return ArucoObservation(
            marker_id=self.cfg.marker_id,
            forward_m=bx,
            left_m=by,
            bearing_rad=bearing,
            normal_yaw_rad=normal_yaw,
            pixel_size=best_px,
        )

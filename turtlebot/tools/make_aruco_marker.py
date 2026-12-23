#!/usr/bin/env python3
"""실물 HOME 벽 부착용 ArUco(DICT_4X4_50, ID=0) 마커 이미지 생성 스크립트.

출력 이미지(기본 step/img/aruco_home_id0.png, 300 DPI 기준 12cm x 12cm 판 안 8cm x 8cm 마커)를
100% 실제 크기(배율 100%, '용지에 맞춤' 해제)로 A4 인쇄해 바닥에서 중심 높이 약 12cm 에 붙이면
시뮬레이션(gen_world.py MARKER_SIZE=0.08)과 정확히 같은 규격이 된다.
"""
from __future__ import annotations

import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, '..', 'ros2_ws', 'src', 'tb3_core')))

from tb3_core.aruco import render_marker_image  # noqa: E402


def main() -> None:
    # 300 DPI 기준: 8cm = 945px(6의 배수인 948px = 8.026cm), 흰 여백 각 2cm = 236px → 전체 1420px (약 12.02cm)
    img = render_marker_image(marker_id=0, marker_px=948, border_px=236)
    # 오려 붙이기 쉽게 바깥 가장자리에 1px 연한 회색 재단선 표시
    img[0, :] = 180
    img[-1, :] = 180
    img[:, 0] = 180
    img[:, -1] = 180
    out = os.path.normpath(os.path.join(HERE, '..', 'step', 'img', 'aruco_home_id0.png'))
    os.makedirs(os.path.dirname(out), exist_ok=True)
    cv2.imwrite(out, img)
    print(f'생성 완료: {out} (300 DPI 100% 인쇄 시 외곽 12cm x 12cm, 검정 마커 8cm x 8cm)')


if __name__ == '__main__':
    main()

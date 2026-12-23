#!/usr/bin/env python3
"""home_01.world 생성기 — 강의장 구석 데모 아레나(2m x 3m, 침실 + 거실, 평평한 벽 HOME + ArUco 마커).

벽·가구·마커 좌표를 여기서 고치고 다시 실행하면 된다.
    python3 gen_world.py > ../worlds/home_01.world

실물 아레나 기준 (12/12~12/15 결정)
- 바닥 2m x 3m, 벽은 높이 30~40cm 가방·상자 → 시뮬 벽 높이 0.35m
- TurtleBot3 Waffle 라이다 높이 0.131m, 카메라 약 0.117m (URDF/SDF 기준)
  → 라이다에 찍히려면 0.15m 이상이어야 한다. 침대도 0.15m 로 둔다.
- 로봇을 월드 원점 (0,0), yaw 0 에서 출발시킨다 (map 좌표 == 월드 좌표).
- (12/15 전환) 3면 독 홈·V자 가이드를 제거하고 평평한 거실 아랫벽(안쪽 면 y=-0.925, x=-0.40, z=0.12)에
  HOME 정차용 ArUco 마커(DICT_4X4_50, ID=0, 검은 외곽 8cm + 흰 여백 총 12cm)를 부착한다.
  평평한 벽이라 저장 맵(home-01.pgm)과 월드 경계가 100% 일치한다.

배치 (map 좌표, m)
    y=1.0  +-----------------------------+------------------+
           |  med_spot(-0.6,0.6)         |           [bed]  |
           |  living                    door    bedroom     |
           |          (0,0)=start  ->    |                  |
           |       [ArUco HOME x=-0.4]   |                  |
    y=-1.0 +-----------------------------+------------------+
         x=-1.0                        x=0.8              x=2.0
"""

WALL_T = 0.15   # 벽 두께 (가방·상자 두께 정도)
WALL_H = 0.35   # 벽 높이 (실물 30~40cm)

X0, X1, Y0, Y1 = -1.0, 2.0, -1.0, 1.0   # 바깥 벽 중심선 (3m x 2m)
PARTITION_X = 0.8                       # 거실 | 침실 칸막이
DOOR = (-0.4, 0.4)                      # 칸막이 문의 실제 통로 구간 y (폭 0.8m)

# HOME ArUco 마커 (DICT_4X4_50, ID=0): 거실 아랫벽 안쪽 면(y = Y0 + WALL_T/2 = -0.925) 중앙 부착
HOME_X = -0.40
HOME_Z = 0.12                           # 카메라 높이(약 0.117m)에 맞춤
MARKER_SIZE = 0.08                      # 검은 외곽 정사각형 한 변 (8cm)
PLATE_SIZE = 0.12                       # 흰 여백 포함 전체 판 크기 (12cm)

# OpenCV DICT_4X4_50 ID=0 의 6x6 격자 (테두리 1칸 포함, 0=검정, 1=흰색, 위→아래 행, 좌→우 열)
ARUCO_4X4_ID0 = [
    [0, 0, 0, 0, 0, 0],
    [0, 1, 0, 1, 1, 0],
    [0, 0, 1, 0, 1, 0],
    [0, 0, 0, 1, 1, 0],
    [0, 0, 0, 1, 0, 0],
    [0, 0, 0, 0, 0, 0],
]

# (x1, y1, x2, y2) 축 정렬 평평한 벽 선분 (저장 맵 home-01.pgm 과 동일)
WALLS = [
    (X0, Y0, X1, Y0),
    (X0, Y1, X1, Y1),
    (X0, Y0, X0, Y1),
    (X1, Y0, X1, Y1),
    # 벽 생성 시 양 끝을 WALL_T/2 씩 늘리므로, 문 쪽 끝은 미리 그만큼 줄여 통로 폭을 정확히 맞춘다
    (PARTITION_X, Y0, PARTITION_X, DOOR[0] - WALL_T / 2),
    (PARTITION_X, DOOR[1] + WALL_T / 2, PARTITION_X, Y1),
]

# 침대는 벽 안쪽 면(바깥 벽 중심선 − WALL_T/2)에 틈 없이 붙인다
BED_SX, BED_SY = 0.30, 0.45
FURNITURE = [
    ("bed", X1 - WALL_T / 2 - BED_SX / 2, Y1 - WALL_T / 2 - BED_SY / 2, BED_SX, BED_SY, 0.15, "0.85 0.85 0.95 1"),
]


def box_link(name, x, y, z, sx, sy, sz, rgba, yaw=0.0):
    return f"""
      <link name="{name}">
        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
        <collision name="col"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>
        <visual name="vis">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
        </visual>
      </link>"""


def aruco_home_link():
    """아랫벽 안쪽 면(+y 방향을 바라봄)에 부착하는 HOME ArUco 마커 시각 전용 링크(충돌체 없음).

    로봇이 거실에서 아랫벽(-y)을 바라볼 때 화면 왼쪽은 +x, 화면 오른쪽은 -x, 화면 위쪽은 +z 이다.
    텍스처 경로·UV 반전 문제를 원천 차단하기 위해 12cm 흰 배경판 위에 6x6 검정 셀(한 칸 8cm/6)을 직접 배치한다.
    """
    wall_face_y = Y0 + WALL_T / 2.0  # -0.9250
    plate_y = wall_face_y + 0.0015   # 벽과 z-fighting 없도록 1.5mm 앞
    cell_y = wall_face_y + 0.0030    # 흰 판보다 1.5mm 앞
    cell = MARKER_SIZE / 6.0
    visuals = [
        f"""
        <visual name="plate">
          <pose>{HOME_X:.4f} {plate_y:.4f} {HOME_Z:.4f} 0 0 0</pose>
          <geometry><box><size>{PLATE_SIZE:.4f} 0.0020 {PLATE_SIZE:.4f}</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><emissive>0.35 0.35 0.35 1</emissive></material>
        </visual>"""
    ]
    # 같은 행에서 연속된 검정 칸은 하나의 가로 막대로 합쳐 visual 개수를 줄이고 경계 틈을 없앤다
    for r, row in enumerate(ARUCO_4X4_ID0):
        z = HOME_Z + (2.5 - r) * cell
        c = 0
        while c < 6:
            if row[c] != 0:
                c += 1
                continue
            c_end = c
            while c_end + 1 < 6 and row[c_end + 1] == 0:
                c_end += 1
            span = c_end - c + 1
            c_mid = (c + c_end) / 2.0
            x = HOME_X + (2.5 - c_mid) * cell  # col 0 = 왼쪽(+x), col 5 = 오른쪽(-x)
            sx = span * cell
            visuals.append(
                f"""
        <visual name="cell_{r}_{c}">
          <pose>{x:.5f} {cell_y:.4f} {z:.5f} 0 0 0</pose>
          <geometry><box><size>{sx:.5f} 0.0020 {cell:.5f}</size></box></geometry>
          <material><ambient>0.02 0.02 0.02 1</ambient><diffuse>0.02 0.02 0.02 1</diffuse></material>
        </visual>"""
            )
            c = c_end + 1
    return f"""
      <link name="aruco_home">{''.join(visuals)}
      </link>"""


def main():
    links = []
    for i, (x1, y1, x2, y2) in enumerate(WALLS):
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        if y1 == y2:   # 가로벽: 양 끝을 두께/2 만큼 늘려 모서리를 막는다
            sx, sy = abs(x2 - x1) + WALL_T, WALL_T
        else:          # 세로벽
            sx, sy = WALL_T, abs(y2 - y1) + WALL_T
        links.append(box_link(f"wall_{i}", cx, cy, WALL_H / 2, sx, sy, WALL_H, "0.9 0.9 0.85 1"))
    for name, x, y, sx, sy, sz, rgba in FURNITURE:
        links.append(box_link(name, x, y, sz / 2, sx, sy, sz, rgba))
    links.append(aruco_home_link())

    print(f"""<?xml version="1.0"?>
<!-- 자동 생성 파일: tb3_home/gen_world.py 를 고치고 다시 생성할 것 -->
<sdf version="1.6">
  <world name="home_01">
    <!-- model://ground_plane, model://sun 을 include 하면 gzserver 가 온라인 모델 DB 조회로 멈출 수 있어 직접 정의 -->
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface><friction><ode><mu>100</mu><mu2>50</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <cast_shadows>false</cast_shadows>
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
    </model>
    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>
    <scene><shadows>false</shadows></scene>
    <model name="home_01">
      <static>true</static>{''.join(links)}
    </model>
  </world>
</sdf>""")


if __name__ == "__main__":
    main()

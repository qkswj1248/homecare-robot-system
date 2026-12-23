"""낮은 침대(10cm) 위 누움 = 수면, 같은 방 바닥 누움 = 낙상. 12/21 실물 좌표·박스 값 사용."""
import math

from tb3_nav.rooms import RoomMap

R = RoomMap({'rooms': {'living': [[-1.44, -1.10], [0.32, -1.10], [0.32, 0.45], [-1.44, 0.45]],
                       'bedroom': [[-2.44, -1.10], [-1.44, -1.10], [-1.44, 0.45], [-2.44, 0.45]]},
             'lying_allowed_zones': {'bed': [[-2.40, 0.27], [-2.29, 0.27], [-2.29, 0.45], [-2.40, 0.45]]}})
ROBOT = (-1.843, -0.098)


def test_on_low_bed_is_sleep():
    name, p = R.bed_in_sight(ROBOT, (-6.48, 4.14))          # 실제 기록: 바닥 투영이 지도 밖 6m
    assert name == 'bed'
    assert R.in_lying_zone(*p, margin=0.10) == 'bed'


def test_floor_in_bedroom_is_not_sleep():
    assert R.bed_in_sight(ROBOT, (-2.05, 0.05)) is None      # 침대 앞 바닥
    assert R.bed_in_sight(ROBOT, (-2.10, -0.60)) is None


def test_small_overshoot_at_wall_is_not_sleep():
    a = math.atan2(0.36 - ROBOT[1], -2.35 - ROBOT[0])        # 침대 방향 벽을 몇 cm 넘은 투영 오차 → 바닥 쪽으로 둔다
    assert R.bed_in_sight(ROBOT, (ROBOT[0] + 0.85 * math.cos(a), ROBOT[1] + 0.85 * math.sin(a))) is None


def test_far_projection_without_bed_is_not_sleep():
    assert R.bed_in_sight(ROBOT, (-6.0, -2.0)) is None
    assert R.bed_in_sight(ROBOT, (3.0, -0.1)) is None


def test_robot_or_zone_unknown():
    assert R.bed_in_sight((5.0, 5.0), (-6.48, 4.14)) is None
    assert RoomMap({'rooms': {'a': [[0, 0], [1, 0], [1, 1], [0, 1]]}}).bed_in_sight((.5, .5), (9, 9)) is None

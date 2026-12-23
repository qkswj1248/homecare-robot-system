import math
import os

import pytest

from tb3_nav.rooms import RoomMap, point_in_polygon

ROOMS_YAML = os.path.join(os.path.dirname(__file__), '..', '..', 'tb3_home', 'maps', 'home-01_rooms.yaml')

SQUARE = [(0, 0), (1, 0), (1, 1), (0, 1)]


def test_point_in_polygon_basic():
    assert point_in_polygon(0.5, 0.5, SQUARE)
    assert not point_in_polygon(1.5, 0.5, SQUARE)
    assert not point_in_polygon(0.5, -0.1, SQUARE)


def test_point_in_polygon_concave():
    # ㄱ자(오목) 다각형: 오른쪽 위 사분면이 빠져 있음
    L = [(0, 0), (2, 0), (2, 1), (1, 1), (1, 2), (0, 2)]
    assert point_in_polygon(0.5, 1.5, L)
    assert point_in_polygon(1.5, 0.5, L)
    assert not point_in_polygon(1.5, 1.5, L)


@pytest.fixture(scope='module')
def rooms():
    return RoomMap.load(ROOMS_YAML)


def test_room_of_home01(rooms):
    assert rooms.map_id == 'home-01'
    assert rooms.room_of(0.0, 0.0) == 'living'      # 출발점
    assert rooms.room_of(1.4, 0.0) == 'bedroom'
    assert rooms.room_of(5.0, 0.0) is None          # 아레나 밖
    assert rooms.room_of(None, None) is None        # 위치 추정 불가


def test_goals_inside_their_room(rooms):
    for name, (x, y, yaw) in rooms.goals.items():
        assert rooms.room_of(x, y) == name, f'{name} 대표 좌표가 방 밖에 있음'
        assert yaw is None or -math.pi <= yaw <= math.pi


def test_goals_not_in_lying_zone(rooms):
    for name, (x, y, _) in rooms.goals.items():
        assert rooms.in_lying_zone(x, y, margin=0.35) is None, f'{name} 대표 좌표가 가구에 붙어 있음'


def test_lying_zone(rooms):
    assert rooms.in_lying_zone(1.75, 0.6) == 'bed'
    assert rooms.in_lying_zone(0.0, 0.0) is None
    assert rooms.in_lying_zone(1.55, 0.6, margin=0.1) == 'bed'


def test_goal_yaw_optional():
    r = RoomMap({'room_goals': {'a': [1, 2], 'b': [1, 2, None], 'c': [1, 2, 0.5]}})
    assert r.goal_of('a') == (1.0, 2.0, None)
    assert r.goal_of('b') == (1.0, 2.0, None)
    assert r.goal_of('c') == (1.0, 2.0, 0.5)
    assert r.goal_of('zzz') is None


def test_no_photo_rooms():
    r = RoomMap({'rooms': {'bathroom': [[0, 0], [1, 0], [1, 1], [0, 1]]}, 'no_photo_rooms': ['bathroom']})
    assert r.room_of(0.5, 0.5) in r.no_photo
    assert RoomMap({}).no_photo == set()
    assert RoomMap.load(ROOMS_YAML).no_photo == {'bathroom'}


def test_med_spot(rooms):
    assert rooms.med_spot == (-0.6, 0.6)
    assert rooms.room_of(*rooms.med_spot) == 'living'
    assert RoomMap({}).med_spot is None
    with pytest.raises(ValueError):
        RoomMap({'med_spot': [-0.6]})


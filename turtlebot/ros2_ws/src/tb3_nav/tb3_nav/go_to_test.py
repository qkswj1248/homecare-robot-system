"""go_to 반복 시험 (Step 2 완료 기준 측정).

    ros2 run tb3_nav go_to_test --cycles 10 --csv /tmp/go_to_test.csv

시험 항목
  1. 방 왕복: bedroom ↔ living 을 cycles 번 (매번 문을 지남). 성공 = arrived + 도착 room 일치 + 목표와 0.20m 이내
  2. 좌표 이동: 아레나 구석 몇 곳 (x, y). 성공 = arrived + 목표와 0.20m 이내
  3. 취소: 이동 시작 3초 뒤 cancel → 바로 idle, 그 뒤 1~3초 사이 이동량 0.05m 이하면 '멈춤'
  4. 실패 처리: 없는 방 이름 → failed(unknown_room), 맵 밖 좌표 → failed, 제한 시간 2초 → failed(timeout)
"""
import argparse
import csv
import math
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args

from tb3_nav.common import DEFAULT_ROOMS, fmt_pose, spin_for, spin_until, wait_for_pose
from tb3_nav.go_to import ARRIVED, FAILED, IDLE, MOVING, GoTo
from tb3_nav.rooms import RoomMap

POS_TOL = 0.20      # NAV2 도착 허용 0.15 + 0.05: stateful goal checker 는 xy 를 통과한 뒤 yaw 를 맞추며 조금 밀릴 수 있음
COORD_GOALS = [(0.30, -0.60), (1.55, -0.60), (1.20, 0.10), (-0.60, -0.10)]


def dist(p, x, y):
    return math.hypot(p[0] - x, p[1] - y) if p else float('inf')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cycles', type=int, default=10)
    ap.add_argument('--rooms', default=DEFAULT_ROOMS)
    ap.add_argument('--timeout', type=float, default=90.0)
    ap.add_argument('--csv', default=None)
    ap.add_argument('--skip', default='', help='건너뛸 항목, 쉼표 구분: rooms,coords,cancel,fail')
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    skip = set(filter(None, args.skip.split(',')))

    rclpy.init()
    node = rclpy.create_node('go_to_test')
    log = node.get_logger()
    rooms = RoomMap.load(args.rooms)
    nav = GoTo(node, rooms, timeout_sec=args.timeout)
    if not wait_for_pose(node, nav, 60.0):
        log.error('위치(TF map→base_footprint)가 안 들어옴: NAV2/AMCL 실행 확인')
        return 2
    rows = []

    def run(kind, target, yaw=None, expect=ARRIVED, expect_error=None):
        t0 = time.monotonic()
        nav.go_to(target, yaw=yaw)
        spin_until(node, lambda: nav.state != MOVING, nav.timeout_sec + 10)
        took = time.monotonic() - t0
        p = nav.pose()
        tg = nav.target
        d = dist(p, tg['x'], tg['y']) if tg and tg['x'] is not None else None
        room = nav.room()
        if expect == ARRIVED:
            ok = nav.state == ARRIVED and d is not None and d <= POS_TOL and \
                (not isinstance(target, str) or room == target)
        else:
            ok = nav.state == expect and (expect_error is None or nav.error == expect_error)
        rows.append({'kind': kind, 'target': target if isinstance(target, str) else f'{target[0]:.2f},{target[1]:.2f}',
                     'state': nav.state, 'error': nav.error or '', 'room': room or '',
                     'dist_to_goal': '' if d is None else f'{d:.3f}', 'sec': f'{took:.1f}', 'ok': int(ok)})
        log.info(f'[{kind}] {rows[-1]["target"]}: {nav.state} {nav.error or ""} room={room} '
                 f'오차={rows[-1]["dist_to_goal"]}m {took:.1f}s → {"OK" if ok else "NG"}')
        return ok

    # 1. 방 왕복
    if 'rooms' not in skip:
        for i in range(args.cycles):
            for r in ('bedroom', 'living'):
                run(f'room{i + 1}', r)

    # 2. 좌표 이동
    if 'coords' not in skip:
        for g in COORD_GOALS:
            run('coord', g)
        run('coord', 'living')       # 다음 시험을 위해 거실로 복귀

    # 3. 취소
    if 'cancel' not in skip:
        t0 = time.monotonic()
        nav.go_to('bedroom')
        spin_for(node, 3.0)
        moving_before = nav.state == MOVING
        nav.cancel()
        state_after = nav.state
        spin_for(node, 1.0)
        p1 = nav.pose()
        spin_for(node, 2.0)
        p2 = nav.pose()
        drift = dist(p1, p2[0], p2[1]) if p1 and p2 else float('inf')
        ok = moving_before and state_after == IDLE and drift <= 0.05
        rows.append({'kind': 'cancel', 'target': 'bedroom', 'state': state_after, 'error': '',
                     'room': nav.room() or '', 'dist_to_goal': f'{drift:.3f}',
                     'sec': f'{time.monotonic() - t0:.1f}', 'ok': int(ok)})
        log.info(f'[cancel] 취소 직후 {state_after}, 취소 1~3초 뒤 이동량 {drift:.3f}m → {"OK" if ok else "NG"} '
                 f'pose={fmt_pose(p2)}')
        run('cancel', 'living')      # 복귀

    # 4. 실패 처리
    if 'fail' not in skip:
        run('fail', 'kitchen', expect=FAILED, expect_error='unknown_room')
        nav.timeout_sec = 45.0
        run('fail', (5.0, 0.0), expect=FAILED)                    # 맵 밖: 경로 없음
        nav.timeout_sec = 2.0
        run('fail', 'bedroom', expect=FAILED, expect_error='timeout')
        nav.timeout_sec = args.timeout
        spin_for(node, 1.0)
        run('fail', 'living')        # 복귀

    # 요약
    print('\n===== go_to 시험 요약 =====')
    kinds = {}
    for r in rows:
        k = 'room' if r['kind'].startswith('room') else r['kind']
        kinds.setdefault(k, []).append(r)
    for k, rs in kinds.items():
        n_ok = sum(r['ok'] for r in rs)
        secs = [float(r['sec']) for r in rs if r['state'] == ARRIVED]
        errs = [float(r['dist_to_goal']) for r in rs if r['state'] == ARRIVED and r['dist_to_goal']]
        extra = ''
        if secs:
            extra = f', 이동 평균 {sum(secs) / len(secs):.1f}s, 위치 오차 평균 {sum(errs) / len(errs):.3f}m 최대 {max(errs):.3f}m'
        print(f'{k:7s} {n_ok}/{len(rs)}{extra}')
    for room in ('bedroom', 'living'):
        rs = [r for r in rows if r['kind'].startswith('room') and r['target'] == room]
        if rs:
            print(f'  {room}: {sum(r["ok"] for r in rs)}/{len(rs)}')
    if args.csv:
        with open(args.csv, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f'CSV: {args.csv}')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(r['ok'] for r in rows) else 1


if __name__ == '__main__':
    sys.exit(main())

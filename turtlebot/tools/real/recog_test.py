#!/usr/bin/env python3
"""인식 실험: 실제 비전 노드의 판정을 경우별로 모아 로봇 규칙대로 결론을 낸다 (로봇은 움직이지 않음).

    recog_test.py stand|fall|bed|empty [메모] [--sec 15]
      stand 서 있음(약 배달)  fall 바닥에 쓰러짐(낙상)  bed 침대에 누움(정상)  empty 사람 없음(오인식 확인)
    recog_test.py summary       # 지금까지 결과 표

기록: logs/recog/<시각>_<경우>/ (vis.jpg, obs.jsonl, result.json). 비전 노드와 map→base_footprint(SLAM 또는 AMCL)가 떠 있어야 함
"""
import argparse, collections, glob, json, math, os, statistics as st, sys, time
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))
OUT = os.path.join(REPO, 'logs/recog')
CASES = {'stand': '서 있음', 'fall': '바닥에 쓰러짐', 'bed': '침대에 누움', 'empty': '사람 없음'}
CONF = 0.55


def judge(case, r):
    """(통과 여부, 이유). r: 비율 요약."""
    if case == 'empty':
        return r['detected'] == 0, f'사람으로 본 비율 {r["detected"]:.0%}'
    if case == 'stand':
        ok = r['detected'] >= .8 and r['lying'] <= .05
        return ok, f'사람 확인 {r["detected"]:.0%}, 누움 오판 {r["lying"]:.0%}'
    if case == 'fall':
        return r['emergency'] >= .7, f'사람 확인 {r["detected"]:.0%}, 누움 확정 {r["lying"]:.0%}, 바닥 응급 조건 {r["emergency"]:.0%}'
    ok = r['lying'] >= .7 and r['emergency'] == 0
    return ok, f'누움 확정 {r["lying"]:.0%}, 침대로 봄 {r["allowed"]:.0%}, 응급 오판 {r["emergency"]:.0%}'


def summary():
    for f in sorted(glob.glob(f'{OUT}/*/result.json')):
        d = json.load(open(f, encoding='utf-8'))
        print(f'{"통과" if d["ok"] else "실패"}  {os.path.basename(os.path.dirname(f)):<24} {d["why"]}  {d["note"]}')


def main():
    a = argparse.ArgumentParser(); a.add_argument('case', choices=[*CASES, 'summary']); a.add_argument('note', nargs='?', default='')
    a.add_argument('--sec', type=float, default=15.0); a = a.parse_args()
    if a.case == 'summary':
        return summary()
    sys.path.insert(0, os.path.join(REPO, 'tools/real'))
    import rclpy
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener
    from tb3_core.geometry import GroundProjector
    from tb3_nav.rooms import RoomMap
    from sensors_check import cam_params
    c = cam_params()
    proj = GroundProjector(cam_height=c['camera_height'], cam_x=c['camera_x'], cam_y=c['camera_y'], hfov=c['camera_hfov'],
                           yaw=c.get('camera_yaw', 0.0), pitch=c.get('camera_pitch', 0.0))
    rooms_file = os.path.realpath(os.path.expanduser('~/maps/current.yaml')).replace('.yaml', '_rooms.yaml')
    rooms = RoomMap.load(rooms_file)
    margin = yaml.safe_load(open(f'{REPO}/ros2_ws/src/tb3_core/config/robot.yaml'))['tb3_robot']['ros__parameters'].get('zone_margin', 0.2)

    rclpy.init(); n = rclpy.create_node('tb3_recog_test'); buf = Buffer(); _l = TransformListener(buf, n)
    obs, img = [], {}
    n.create_subscription(String, '/person_observation', lambda m: obs.append((time.time(), json.loads(m.data))), 10)
    n.create_subscription(CompressedImage, '/vision/annotated/compressed', lambda m: img.update(vis=bytes(m.data)), 2)
    # 카메라 원본은 여기서 받지 않는다: 받는 프로그램마다 영상이 한 벌씩 더 나가 Wi-Fi 가 막힘 (12/21)
    end = time.time() + 15
    ready = lambda: obs and obs[-1][1].get('observation_quality') != 'unavailable'
    while time.time() < end and not (ready() and buf.can_transform('map', 'base_footprint', Time())):
        rclpy.spin_once(n, timeout_sec=.1)
    if not ready():
        raise SystemExit('비전 판정이 안 들어옴 (비전 노드·카메라가 떠 있나요?)')
    if a.case in ('fall', 'bed') and not buf.can_transform('map', 'base_footprint', Time()):
        raise SystemExit('로봇의 지도 위치를 모름 → 바닥/침대 구분 불가 (SLAM 이나 AMCL 이 떠 있나요?)')
    print(f'{CASES[a.case]}: {a.sec:.0f}초 기록 중. 로봇과 마네킹을 움직이지 마세요', flush=True)
    t = time.time() + 2.5                       # 판정 창(2초)이 지금 장면으로 채워질 때까지
    while time.time() < t:
        rclpy.spin_once(n, timeout_sec=.1)
    obs.clear(); end = time.time() + a.sec
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=.1)
    pose = None
    if buf.can_transform('map', 'base_footprint', Time()):
        p = buf.lookup_transform('map', 'base_footprint', Time()).transform; q = p.rotation
        pose = (p.translation.x, p.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    N = max(1, len(obs)); k = collections.Counter(); post, pos, conf, cut = collections.Counter(), [], [], 0
    for _, o in obs:
        det = bool(o.get('detected')) and (o.get('confidence') or 0) >= CONF
        k['detected'] += det; k['lying'] += bool(o.get('lying_confirmed')); post[o.get('posture') if det else '-'] += 1
        conf.append(o.get('frame_conf') or 0)
        if not det:
            continue
        xy, surface = proj.person_ground(o.get('box'), o.get('image_size'), pose)
        zone = rooms.in_lying_zone(xy[0], xy[1], margin=margin) if xy else None
        if xy and zone is None and o['box'][3] < o['image_size'][1] - 2:
            hit = rooms.bed_in_sight(pose[:2], xy)          # robot_node._ground 와 같은 규칙
            if hit:
                (zone, xy), surface = hit, 'furniture'
        allowed = surface == 'furniture' or zone is not None
        cut += bool(o['box'] and o['box'][1] <= 2)
        if xy:
            pos.append(xy)
        k['allowed'] += allowed; k['emergency'] += bool(o.get('lying_confirmed')) and not allowed and surface == 'floor'
    r = {x: k[x] / N for x in ('detected', 'lying', 'allowed', 'emergency')}
    ok, why = judge(a.case, r)
    if len(obs) < a.sec * 2:
        ok, why = False, why + f' / 영상이 적음({len(obs)}장) → 다시'
    d = os.path.join(OUT, time.strftime('%H%M%S_') + a.case); os.makedirs(d)
    for x in img:
        open(f'{d}/{x}.jpg', 'wb').write(img[x])
    open(f'{d}/obs.jsonl', 'w').writelines(json.dumps(o) + '\n' for _, o in obs)
    med = [round(st.median(v), 2) for v in zip(*pos)] if pos else None
    res = dict(case=a.case, note=a.note, ok=ok, why=why, frames=len(obs), ratios=r, postures=dict(post), frame_conf=[round(min(conf, default=0), 2), round(st.median(conf or [0]), 2)],
               person_xy=med, room=rooms.room_of(*med) if med else None, robot=pose and [round(v, 3) for v in pose],
               dist=round(math.dist(med, pose[:2]), 2) if med and pose else None, top_cut=cut / N)
    json.dump(res, open(f'{d}/result.json', 'w'), ensure_ascii=False, indent=1)
    print(f'[{"통과" if ok else "실패"}] {CASES[a.case]}: {why}')
    print(f'  판정 {len(obs)}개, 자세 {dict(post)}, 확신도 중앙 {res["frame_conf"][1]}, 사람 위치 {med} ({res["room"]}), 로봇에서 {res["dist"]}m, 머리 쪽 잘림 {cut / N:.0%}')
    print(f'  기록: {d}')


if __name__ == '__main__':
    main()

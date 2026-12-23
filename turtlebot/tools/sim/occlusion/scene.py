"""Robot-only shelf demo. Positions in Gazebo world coordinates (metres)."""
import math
from pathlib import Path
import subprocess
import time

SHELF = (-.6875, .35, .08)
FIGURE = ('lying_side', -.60, .60, .75)


def place_shelf():
    x, y, z = SHELF
    cmd = ['ros2', 'run', 'gazebo_ros', 'spawn_entity.py', '-entity', 'shelf',
           '-file', str(Path(__file__).with_name('shelf.sdf')), '-x', str(x), '-y', str(y), '-z', str(z)]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    if 'Successfully spawned' not in p.stdout + p.stderr:
        raise RuntimeError((p.stdout + p.stderr)[-400:])


def hidden(pose):
    """Estimate if the horizontal sightline to the torso intersects the shelf.
    Both camera and mannequin are below the shelf top. Pose is AMCL, not ground truth.
    """
    yaw = pose['yaw']
    x = pose['x'] + .069 * math.cos(yaw) + .047 * math.sin(yaw)
    y = pose['y'] + .069 * math.sin(yaw) - .047 * math.cos(yaw)
    enter, leave = 0., 1.
    for origin, target, center, half in zip((x,y), FIGURE[1:3], SHELF, (.2375,.03)):
        if abs(target-origin) < 1e-8:
            if abs(origin-center) > half:
                return False
            continue
        lo, hi = sorted((center+s*half-origin)/(target-origin) for s in (-1,1))
        enter, leave = max(enter, lo), min(leave, hi)
    return enter <= leave


class Evidence:
    def __init__(self, node, out, caption):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CompressedImage
        self.node, self.caption = node, caption
        self.folder = Path(out) / 'occluded' / time.strftime('%Y%m%d-%H%M%S')
        self.folder.mkdir(parents=True)
        self.frame = None
        self.sub = node.create_subscription(CompressedImage, '/vision/annotated/compressed',
                                             self.update, qos_profile_sensor_data)
        self.arrivals = 0

    def update(self, msg):
        self.frame = msg

    def snapshot(self, name):
        if self.frame:
            (self.folder / (name + '.jpg')).write_bytes(bytes(self.frame.data))

    def observe(self, events):
        arrivals = [e for e in events if e['type'] == 'arrived']
        if len(arrivals) > self.arrivals:
            self.arrivals = len(arrivals)
            self.snapshot(f'view_{self.arrivals}')
            self.caption(f'관찰 위치 {self.arrivals} · ' + ('책장 앞에서 탐색' if self.arrivals == 1 else '다른 방향에서 재탐색'))

    def finish(self, events):
        import json
        self.node.destroy_subscription(self.sub)
        (self.folder / 'events.json').write_text(json.dumps(events, indent=2, ensure_ascii=False), encoding='utf8')
        arrivals = [e['pose'] for e in events if e['type']=='arrived' and e.get('pose')]
        found = next((e for e in events if e['type']=='person_found'), {})
        final = found.get('pose')
        if not arrivals or not final:
            return False
        first = arrivals[0]
        distance = math.hypot(first['x']-final['x'], first['y']-final['y'])
        self.caption(f'첫 도착과 발견 위치 간격 {distance:.2f}m · 시야 자료 {self.folder}')
        lying = any((e.get('evidence') or {}).get('posture') == 'lying' and
                    e['evidence'].get('surface') == 'floor' for e in events)
        upgraded = any(e['type'] == 'assessment_updated' and e.get('severity') == 'emergency' for e in events)
        return (upgraded and len(arrivals) >= 2 and distance > .15 and hidden(first) and not hidden(final)
                and lying and any(e['type']=='capture_done' and (e.get('detail') or {}).get('total',0) > 0 for e in events))


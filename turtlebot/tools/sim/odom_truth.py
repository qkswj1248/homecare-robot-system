import math
import sys

import yaml

try:
    d = yaml.safe_load(open(sys.argv[1], encoding='utf-8').read().split('---')[0])
    p, q = d['position'], d['orientation']
except Exception as e:  # noqa: BLE001
    print(f'(/odom 읽기 실패: {e})')
    sys.exit(0)
yaw = math.atan2(2 * (q['w'] * q['z'] + q['x'] * q['y']), 1 - 2 * (q['y'] ** 2 + q['z'] ** 2))
# 로봇이 -y(벽)를 볼 때 로봇 왼쪽 = +x → 옆오차(왼쪽 +) = x - (-0.40)
print(f"Gazebo 실제(/odom) x={p['x']:.3f} y={p['y']:.3f} yaw={yaw:.3f} → 마커 중심선 대비 옆오차 "
      f"{(p['x'] + 0.40) * 100:+.1f}cm, base_footprint~벽면 {p['y'] + 0.925:.3f}m")

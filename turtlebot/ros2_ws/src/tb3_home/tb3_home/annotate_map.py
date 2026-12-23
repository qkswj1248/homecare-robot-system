#!/usr/bin/env python3
"""저장된 맵(pgm+yaml)에 방 경계·누워도 되는 구역을 겹쳐 PNG 로 저장하고, 맵 품질을 간단히 점검한다.

    ros2 run tb3_home annotate_map --map maps/home-01.yaml --rooms maps/home-01_rooms.yaml \
        --out maps/home-01_annotated.png

맵 yaml 의 핵심 필드
  resolution: 픽셀 1칸의 실제 크기(m)
  origin: [x, y, yaw]  이미지 '왼쪽 아래' 픽셀이 map 좌표로 어디인지
  → map 좌표 (x, y) 의 픽셀 = ((x - ox) / res,  H - 1 - (y - oy) / res)   (이미지는 위가 0행이라 y 를 뒤집음)
"""
import argparse
import os

import yaml
from PIL import Image, ImageDraw

COLORS = {'living': (66, 135, 245), 'kitchen': (245, 166, 35),
          'bedroom': (126, 87, 194), 'bathroom': (38, 166, 154)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--rooms', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--scale', type=int, default=4)
    a = ap.parse_args()

    with open(a.map) as f:
        m = yaml.safe_load(f)
    with open(a.rooms) as f:
        z = yaml.safe_load(f)
    img_path = m['image'] if os.path.isabs(m['image']) else os.path.join(os.path.dirname(a.map), m['image'])
    gray = Image.open(img_path)
    W, H = gray.size
    res = m['resolution']
    ox, oy = m['origin'][0], m['origin'][1]

    # 품질 점검: 점유(검정)/빈칸(흰)/미지(회색) 비율
    px = list(gray.getdata())
    occ = sum(1 for p in px if p < 50)
    free = sum(1 for p in px if p > 250)
    print(f'size {W}x{H}px = {W * res:.2f} x {H * res:.2f} m, res {res}, origin ({ox:.2f}, {oy:.2f})')
    print(f'occupied {occ}px, free {free}px ({free * res * res:.1f} m^2), unknown {len(px) - occ - free}px')

    s = a.scale
    img = gray.convert('RGB').resize((W * s, H * s), Image.NEAREST)
    over = Image.new('RGBA', img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)

    def to_px(x, y):
        return ((x - ox) / res * s, (H - (y - oy) / res) * s)

    for name, poly in z.get('rooms', {}).items():
        c = COLORS.get(name, (200, 0, 0))
        pts = [to_px(x, y) for x, y in poly]
        d.polygon(pts, fill=c + (40,), outline=c + (255,))
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)
        d.text((cx - 20, cy - 5), name, fill=c + (255,))
    for name, poly in z.get('lying_allowed_zones', {}).items():
        pts = [to_px(x, y) for x, y in poly]
        d.polygon(pts, fill=(255, 0, 0, 50), outline=(220, 0, 0, 255))
        d.text((pts[0][0] + 3, pts[3][1] + 3), name, fill=(220, 0, 0, 255))
    # map 원점(로봇 출발점) 표시
    x0, y0 = to_px(0, 0)
    d.ellipse([x0 - 5, y0 - 5, x0 + 5, y0 + 5], fill=(255, 0, 0, 255))
    d.text((x0 + 7, y0 - 6), '(0,0) start', fill=(255, 0, 0, 255))

    Image.alpha_composite(img.convert('RGBA'), over).convert('RGB').save(a.out)
    print('saved', a.out)


if __name__ == '__main__':
    main()

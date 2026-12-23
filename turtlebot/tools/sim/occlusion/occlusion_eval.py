"""가림 비교 실측: 고정 카메라 영상을 로봇과 같은 YOLO Pose 파이프라인(회전 추론 포함)으로 평가.

    python3 occlusion_eval.py [결과 폴더=~/tb3_sim_out/occlusion] [모델=~/tb3_models/yolo26m-pose.pt]

자리(P1..P4)마다: 확정 검출률(conf >= 0.55), 후보 검출률(>= 0.30), 확정 + 누움 프레임 비율, 대표 프레임 그림.
로봇 결과(occlusion_robot.json)와 묶어 표로 쓴다 → occlusion_table.md
"""
import glob
import json
import os
import sys

import cv2

from tb3_vision.pose_core import PoseDetector, draw

D = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/tb3_sim_out/occlusion')
MODEL = os.path.expanduser(sys.argv[2] if len(sys.argv) > 2 else '~/tb3_models/yolo26m-pose.pt')
DESC = {'P1': '트인 바닥(대조군)', 'P2': '책장 뒤(몸 x 방향)', 'P3': '책장 뒤(몸 y 방향)', 'P4': '트인 바닥, 머리가 카메라 쪽'}

det = PoseDetector(model=MODEL, imgsz=640, device='0', rotate='fallback')
robot = {}
rp = os.path.join(D, 'occlusion_robot.json')
if os.path.exists(rp):
    robot = json.load(open(rp, encoding='utf-8'))
rows = []
for tag in sorted(DESC):
    files = sorted(glob.glob(os.path.join(D, tag, '*.jpg')))
    if not files:
        continue
    sure = cand = lying = 0
    best = None
    for fp in files:
        img = cv2.imread(fp)
        fr = det.infer(img)
        sure += fr.conf >= 0.55
        cand += fr.conf >= 0.30
        lying += fr.conf >= 0.55 and fr.frame_posture == 'lying'
        if best is None or fr.conf > best[0].conf:
            best = (fr, img)
    n = len(files)
    cv2.imwrite(os.path.join(D, f'{tag}_fixed_best.jpg'), draw(best[1], best[0]))
    r = robot.get(tag, {})
    rows.append((tag, DESC[tag], n, sure / n, cand / n, lying / n, round(best[0].conf, 2),
                 r.get('result', '-'), r.get('sec', '-')))
    print(f'{tag} {DESC[tag]}: 고정 카메라 {n}장 확정 {sure / n:.0%} 후보 {cand / n:.0%} 누움 확정 {lying / n:.0%} '
          f'(최고 conf {best[0].conf:.2f}) | 로봇 경로 A {r.get("result", "-")} {r.get("sec", "-")}s')
with open(os.path.join(D, 'occlusion_table.md'), 'w', encoding='utf-8') as f:
    f.write('| 자리 | 설명 | 고정 카메라 장수 | 확정 검출(≥0.55) | 후보(≥0.30) | 확정+누움 | 최고 conf | 로봇 경로 A | 걸린 시간(s) |\n')
    f.write('|---|---|---|---|---|---|---|---|---|\n')
    for t in rows:
        f.write(f'| {t[0]} | {t[1]} | {t[2]} | {t[3]:.0%} | {t[4]:.0%} | {t[5]:.0%} | {t[6]} | {t[7]} | {t[8]} |\n')
print('표:', os.path.join(D, 'occlusion_table.md'))

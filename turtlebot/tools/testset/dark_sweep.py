"""어두움 임계값(vision.yaml dark_thresh) 정하기: 웹캠 밝기 ↔ 사람 인식 conf 를 기록 (12/13 설계 결정 3번).

    ..\\..\\.venv\\Scripts\\python dark_sweep.py --camera 1 --sec 90

마네킹(또는 사람)을 바닥에 눕혀 두고 시작한 뒤, 90초 동안 조명을 단계적으로 줄인다
(천장등 → 스탠드 → 커튼 → 모두 끔). 창은 q 로 일찍 끝낼 수 있다.
결과: testset/dark_sweep_<시각>.csv (t, brightness, conf, posture) 와 밝기 구간별 요약.
  → 확정 검출(conf>=0.55)이 무너지기 시작하는 밝기보다 조금 높게 dark_thresh 를 잡는다.
주의: 사진을 디지털로 어둡게 만들면 YOLO 가 거의 그대로 잡는다 (12/13 시뮬 영상 실험: 밝기 10 까지 conf 0.76).
실제 저조도는 잡음·흐림·자동 노출이 문제라 실제 카메라로 재야 한다. 실물 Pi 카메라는 12/21 에 같은 방법으로 확인.
"""
import argparse
import csv
import os
import sys
import time
from datetime import datetime

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'ros2_ws', 'src', 'tb3_vision'))
from tb3_vision.pose_core import PoseDetector, brightness, draw  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=1)
    ap.add_argument('--sec', type=float, default=90.0)
    ap.add_argument('--model', default=os.path.join(ROOT, 'figure_3d', 'yolo26m-pose.pt'))
    ap.add_argument('--out', default=os.path.join(ROOT, 'testset'))
    a = ap.parse_args()
    det = PoseDetector(model=a.model, device='0', rotate='fallback')
    cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, f'dark_sweep_{datetime.now():%Y%m%d_%H%M}.csv')
    rows, t0 = [], time.time()
    while time.time() - t0 < a.sec:
        ok, frame = cap.read()
        if not ok:
            break
        fr = det.infer(frame)
        b = brightness(frame)
        rows.append((round(time.time() - t0, 2), b, round(fr.conf, 3), fr.frame_posture))
        vis = draw(frame, fr)
        cv2.putText(vis, f'brightness {b:.0f}  conf {fr.conf:.2f}', (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 255), 2, cv2.LINE_AA)
        cv2.imshow('dark sweep', vis)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(['t', 'brightness', 'conf', 'posture'])
        w.writerows(rows)
    print('기록:', path)
    print('밝기 구간 | 프레임 | 확정 검출(>=0.55) | 누움')
    for lo in range(0, 200, 10):
        sel = [r for r in rows if lo <= r[1] < lo + 10]
        if sel:
            sure = sum(r[2] >= 0.55 for r in sel)
            lying = sum(r[2] >= 0.55 and r[3] == 'lying' for r in sel)
            print(f'{lo:3d}~{lo + 9:3d} | {len(sel):4d} | {sure / len(sel):5.0%} | {lying / len(sel):5.0%}')


if __name__ == '__main__':
    main()

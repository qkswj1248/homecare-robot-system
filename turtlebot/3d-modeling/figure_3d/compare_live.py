"""회전 추론 전/후 실시간 비교 창.

같은 카메라 프레임을 왼쪽은 '원본만'(기존 방식), 오른쪽은 '원본 + 90° 회전 2장'(회전 추론)으로 판정해 나란히 보여 준다.
각 패널 아래에 최근 30프레임 검출률(conf >= 0.55)을 표시한다.

    .venv/Scripts/python figure_3d/compare_live.py --camera 1
키: [s] 비교 화면 저장(figure_3d/runs/compare_*.jpg)  [q] 종료
"""
import argparse
import collections
import os
import time

import cv2
from ultralytics import YOLO

import measure_figure as mf


def panel(vis, title, hist, color):
    rate = sum(hist) / len(hist) if hist else 0.0
    h, w = vis.shape[:2]
    cv2.rectangle(vis, (0, h - 34), (w, h), (18, 20, 24), -1)
    cv2.putText(vis, f"{title}   detect(last {len(hist)}): {rate * 100:.0f}%", (8, h - 11),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    return vis


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=1)
    ap.add_argument("--model", default=os.path.join(mf.HERE, "yolo26n-pose.pt"))
    ap.add_argument("--device", default="0")
    a = ap.parse_args()
    base = dict(imgsz=640, show_conf=0.10, device=a.device, person_conf=0.55, cand_conf=0.30, torso_deg=35.0)
    before = argparse.Namespace(rotate="off", **base)
    after = argparse.Namespace(rotate="always", **base)

    model = YOLO(a.model)
    cap = mf.open_cam(a.camera)
    if not cap.isOpened():
        raise SystemExit(f"카메라 {a.camera} 를 열 수 없음")
    hb, ha = collections.deque(maxlen=30), collections.deque(maxlen=30)
    print("왼쪽 = 기존(원본만), 오른쪽 = 회전 추론.  [s] 저장  [q] 종료")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        rb, vb = mf.process(model, frame, before)
        ra, va = mf.process(model, frame, after)
        hb.append(rb["detected"])
        ha.append(ra["detected"])
        view = cv2.hconcat([panel(vb, "BEFORE: original only", hb, (120, 160, 255)),
                            panel(va, "AFTER: + rotation 90", ha, (120, 255, 120))])
        cv2.imshow("compare_live (q: quit, s: save)", view)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("s"):
            os.makedirs(mf.RUNS, exist_ok=True)
            p = os.path.join(mf.RUNS, f"compare_{time.strftime('%H%M%S')}.jpg")
            cv2.imwrite(p, view)
            print("저장:", p)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

"""윈도우 웹캠으로 Step 4 판정 모듈 시험 (ROS 비전 노드와 같은 코드: tb3_vision.pose_core + posture).

    cd figure_3d
    ../.venv/Scripts/python live_posture.py --camera 1                 # 실시간 보기 (q 종료, s 캡처, r 녹화 토글)
    ../.venv/Scripts/python live_posture.py --camera 1 --trials 10      # 완료 기준 시험

시험 모드(--trials N): 장면마다 N회. SPACE 를 누르면 trial_sec(4초) 동안 판정하고,
  - stand / sit / lie: 마지막 순간의 posture 가 기대값이면 성공
  - bend(옆모습, 허리 1초 굽혔다 펴기): 4초 동안 한 번도 lying 으로 '확정'되지 않으면 성공
    (확정 = 최근 2초 중 70% 이상 누움. 2초 넘게 굽히고 있으면 실패할 수 있음)
결과는 runs/posture_<시각>/summary.csv 와 장면별 대표 이미지로 저장.
"""
import argparse
import csv
import os
import sys
import time
from datetime import datetime

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros2_ws', 'src', 'tb3_vision'))
from tb3_vision.pose_core import PoseDetector, draw  # noqa: E402
from tb3_vision.posture import PostureTracker  # noqa: E402

SCENES = [  # (이름, 기대, 창 안내(영어), 콘솔 안내)
    ('stand', 'standing', 'STAND facing camera', '서 있기 (정면)'),
    ('sit', 'sitting', 'SIT on a chair, side view', '의자에 앉기 (옆모습이 잘 보이게)'),
    ('lie', 'lying', 'LIE on the floor, body across view', '바닥에 눕기 (몸이 화면 가로)'),
    ('bend', 'not_lying', 'SIDE view: bend at waist ~1s, stand up', '옆모습으로 서서 허리를 1초쯤 깊이 굽혔다가 다시 서기 (물건 줍기)'),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=1)
    ap.add_argument('--model', default=os.path.join(HERE, 'yolo26m-pose.pt'))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--device', default='0')
    ap.add_argument('--rotate', default='fallback')
    ap.add_argument('--trials', type=int, default=0)
    ap.add_argument('--trial-sec', type=float, default=4.0)
    ap.add_argument('--scenes', default='stand,sit,lie,bend')
    a = ap.parse_args()

    det = PoseDetector(model=a.model, imgsz=a.imgsz, device=a.device, rotate=a.rotate)
    det.warmup()
    tr = PostureTracker()
    cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        sys.exit(f'카메라 {a.camera} 를 열 수 없음')
    out_dir = os.path.join(HERE, 'runs', 'posture_' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)
    writer = None
    fps_t, fps_n, fps = time.monotonic(), 0, 0.0

    scenes = [s for s in SCENES if s[0] in a.scenes.split(',')] if a.trials else []
    results = []
    si, trial, trial_end, saw_lying = 0, 0, None, False
    if scenes:
        print(f'[시험] {scenes[0][3]} — SPACE 로 1회({a.trial_sec:.0f}초) 시작, n 다음 장면, q 종료')

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        fr = det.infer(frame)
        now = time.monotonic()
        tr.update(fr, now)
        obs = tr.observation(now, observed_at=datetime.now().astimezone().isoformat(timespec='milliseconds'))
        vis = draw(frame, fr, obs)
        fps_n += 1
        if now - fps_t >= 1.0:
            fps, fps_t, fps_n = fps_n / (now - fps_t), now, 0
        cv2.putText(vis, f'{fps:.1f} fps', (vis.shape[1] - 90, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

        if scenes and si < len(scenes):
            name, expect, guide, _ = scenes[si]
            if trial_end is not None:
                saw_lying = saw_lying or obs['lying_confirmed']
                left = trial_end - now
                cv2.putText(vis, f'{name} #{trial + 1} {left:.1f}s', (8, 470), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                            (0, 0, 255), 2)
                if left <= 0:
                    got = obs['posture']
                    success = (not saw_lying) if expect == 'not_lying' else (got == expect)
                    results.append({'scene': name, 'trial': trial + 1, 'expect': expect, 'posture': got,
                                    'saw_lying_confirmed': int(saw_lying), 'confidence': obs['confidence'],
                                    'ok': int(success), 'fps': round(fps, 1), 'infer_ms': round(fr.infer_ms, 1)})
                    cv2.imwrite(os.path.join(out_dir, f'{name}_{trial + 1:02d}.jpg'), vis)
                    print(f'  {name} #{trial + 1}: {got} (lying 확정 {"있음" if saw_lying else "없음"}) → '
                          f'{"OK" if success else "NG"}')
                    trial, trial_end = trial + 1, None
                    if trial >= a.trials:
                        si, trial = si + 1, 0
                        if si < len(scenes):
                            print(f'[시험] {scenes[si][3]} — SPACE 로 시작')
            else:
                cv2.putText(vis, f'[{name} {trial + 1}/{a.trials}] {guide} - SPACE', (8, 470),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        if writer is not None:
            writer.write(vis)
            cv2.circle(vis, (vis.shape[1] - 20, 100), 8, (0, 0, 255), -1)
        cv2.imshow('live_posture', vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q') or (scenes and si >= len(scenes)):
            break
        if k == ord(' ') and scenes and trial_end is None and si < len(scenes):
            tr.reset()
            trial_end, saw_lying = now + a.trial_sec, False
        elif k == ord('n') and scenes and trial_end is None:
            si, trial = si + 1, 0
        elif k == ord('s'):
            p = os.path.join(out_dir, f'snap_{datetime.now().strftime("%H%M%S")}.jpg')
            cv2.imwrite(p, vis)
            print('저장', p)
        elif k == ord('r'):
            if writer is None:
                p = os.path.join(out_dir, f'rec_{datetime.now().strftime("%H%M%S")}.mp4')
                writer = cv2.VideoWriter(p, cv2.VideoWriter_fourcc(*'mp4v'), max(fps, 5.0), (vis.shape[1], vis.shape[0]))
                print('녹화 시작', p)
            else:
                writer.release()
                writer = None
                print('녹화 끝')
    cap.release()
    if writer is not None:
        writer.release()
    cv2.destroyAllWindows()
    if results:
        with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
            w.writeheader()
            w.writerows(results)
        print('\n===== 결과 =====')
        for name, *_ in scenes:
            rs = [r for r in results if r['scene'] == name]
            if rs:
                print(f'{name:6s} {sum(r["ok"] for r in rs)}/{len(rs)}')
        print(f'fps 평균 {sum(r["fps"] for r in results) / len(results):.1f}, 저장: {out_dir}')


if __name__ == '__main__':
    main()

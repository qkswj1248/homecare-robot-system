"""실인체 시점 의존성 측정 (혼자 촬영). 로봇 비전과 같은 코드(tb3_vision.pose_core + posture)로 판정.

목적: "누운 사람의 인식은 카메라에 대한 몸 방향에 달려 있다(머리·발이 카메라 쪽이면 못 잡음)"는 현상이
      마네킹만이 아니라 실제 사람에서도 나오는지 확인. 시점 이동은 '몸 방향을 바꿔 눕기'로 모사한다.

    cd figure_3d
    ../.venv/Scripts/python viewpoint_human.py --camera 1 --dist 1.8 --cam-h 0.11
    ../.venv/Scripts/python viewpoint_human.py --camera 1 --scenarios S2          # 한 시나리오만
    (옵션: --scenarios S1,S2,S3,S4 --repeats 2 --prep 15 --clip 10)

시나리오 (카메라 기준 몸 방향)
  S1 옆: 몸이 화면을 가로지르게 눕기        — 고정 카메라가 '잘 보는' 기준
  S2 머리: 머리를 카메라 쪽, 몸은 멀어지게    — 고정 카메라가 '놓치는' 경우 (예상)
  S3 발: 발을 카메라 쪽, 몸은 멀어지게        — 고정 카메라가 '놓치는' 경우 (예상)
  S4 대각: 카메라에 대해 45° 비스듬히         — 중간 (선택)
  S6A 가림: 침대가 몸 일부(하체 또는 상체 절반)를 가리는 카메라 자리 — '고정 카메라'
  S6B 옮김: 몸은 그대로, 카메라만 몸 전체가 보이는 자리로 옮김     — '로봇이 자리를 옮긴 뒤'
      → S6A 에서 판정이 흔들리고 S6B 에서 확정되는지 (능동 인지의 실인체 근거)
      ../.venv/Scripts/python viewpoint_human.py --camera 1 --scenarios S6A,S6B --note "하체 가림"

조작: 촬영 한 번마다 SPACE.
  SPACE → 준비(prep 초, 마지막 3초 짧은 삐) → 긴 삐 = 측정 시작 → clip 초 가만히 → 짧은 삐 두 번 = 끝 → 대기
  r = 방금 찍은 것 다시 찍기, n = 이 촬영 건너뛰기, q = 종료 (그때까지 결과는 저장됨)
결과: runs/viewpoint_<시각>/<시나리오>/ 에 촬영별 원본 영상(mp4)·대표 이미지, 상위 폴더에 summary.csv.
"""
import argparse
import csv
import os
import statistics
import sys
import threading
import time
from datetime import datetime

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'ros2_ws', 'src', 'tb3_vision'))
from tb3_vision.pose_core import PoseDetector, draw  # noqa: E402
from tb3_vision.posture import PostureTracker  # noqa: E402

try:
    import winsound
except ImportError:          # 윈도우가 아니면 소리 없음
    winsound = None

SCENARIOS = {   # ID: (이름, 창 안내(영어), 콘솔 안내)
    'S1': ('side', 'S1 SIDE: lie ACROSS the view', 'S1 옆: 몸이 화면을 가로지르게 눕기'),
    'S2': ('head', 'S2 HEAD toward camera', 'S2 머리: 머리를 카메라 쪽으로, 몸은 카메라에서 멀어지게 눕기'),
    'S3': ('feet', 'S3 FEET toward camera', 'S3 발: 발을 카메라 쪽으로, 몸은 카메라에서 멀어지게 눕기'),
    'S4': ('diag', 'S4 DIAGONAL 45 deg', 'S4 대각: 카메라에 대해 45° 비스듬히 눕기'),
    'S6A': ('occluded', 'S6A OCCLUDED: bed hides part of body',
            'S6A 가림: 침대 옆 바닥에 눕고, 침대가 몸 일부(하체 또는 상체 절반)를 가리는 자리에 카메라 (높이 11cm)'),
    'S6B': ('moved', 'S6B MOVED: same body, camera sees all',
            'S6B 옮김: 몸은 S6A 와 같은 자리·자세 그대로, 카메라만 몸 전체가 보이는 자리로 옮김 (높이 11cm)'),
}
FIELDS = ['scenario', 'pose', 'rep', 'frames', 'detect_rate', 'lying_rate', 'lying_confirmed', 'confirmed_at_s',
          'median_conf', 'variants', 'dist_m', 'cam_h_m', 'model', 'note', 'time']


def beep(freq, ms, n=1):
    def run():
        for _ in range(n):
            if winsound:
                winsound.Beep(freq, ms)
            time.sleep(0.08)
    threading.Thread(target=run, daemon=True).start()


def big_text(img, text, y, scale=1.0, color=(0, 255, 255)):
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 5)
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2)


def save_summary(out_dir, results):
    with open(os.path.join(out_dir, 'summary.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(results)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=1)
    ap.add_argument('--model', default=os.path.join(HERE, 'yolo26m-pose.pt'))
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--device', default='0')
    ap.add_argument('--rotate', default='fallback')
    ap.add_argument('--scenarios', default='S1,S2,S3', help='쉼표 목록: ' + ','.join(SCENARIOS))
    ap.add_argument('--repeats', type=int, default=2, help='시나리오마다 촬영 횟수')
    ap.add_argument('--prep', type=float, default=15.0, help='SPACE 뒤 자세 잡는 시간(초)')
    ap.add_argument('--clip', type=float, default=10.0, help='측정 시간(초)')
    ap.add_argument('--dist', type=float, default=None, help='카메라~몸 중심 거리(m), 기록용')
    ap.add_argument('--cam-h', type=float, default=None, help='카메라 렌즈 높이(m), 기록용')
    ap.add_argument('--note', default='', help='기록용 메모 (예: "하체 가림")')
    a = ap.parse_args()
    sids = [s.strip().upper() for s in a.scenarios.split(',') if s.strip().upper() in SCENARIOS]
    if not sids:
        sys.exit(f'시나리오가 없습니다: {a.scenarios} (가능: {",".join(SCENARIOS)})')
    plan = [(s, r + 1) for s in sids for r in range(a.repeats)]   # 시나리오별로 묶어서

    det = PoseDetector(model=a.model, imgsz=a.imgsz, device=a.device, rotate=a.rotate)
    det.warmup()
    tr = PostureTracker()
    cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        sys.exit(f'카메라 {a.camera} 를 열 수 없음 (--camera 0 으로 시도)')
    out_dir = os.path.join(HERE, 'runs', 'viewpoint_' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out_dir, exist_ok=True)
    print(f'저장 폴더: {out_dir}')
    print('촬영 순서: ' + ', '.join(f'{s}#{r}' for s, r in plan))
    print('촬영마다 SPACE (r 다시 찍기, n 건너뛰기, q 종료)')
    print(f'[다음] {SCENARIOS[plan[0][0]][2]} (#1)')

    state, idx, t0 = 'wait', 0, 0.0
    beeped, writer, rec, results, last_done = set(), None, None, [], None
    while idx < len(plan):
        ok, frame = cap.read()
        if not ok:
            continue
        now = time.monotonic()
        fr = det.infer(frame)
        tr.update(fr, now)
        obs = tr.observation(now)
        vis = draw(frame, fr, obs)
        sid, rep = plan[idx]
        pose = SCENARIOS[sid][0]

        if state == 'wait':
            big_text(vis, f'NEXT [{idx + 1}/{len(plan)}] {SCENARIOS[sid][1]} #{rep}', 420, 0.6)
            big_text(vis, 'SPACE: start   r: redo last   n: skip   q: quit', 455, 0.55)
        elif state == 'prep':
            left = a.prep - (now - t0)
            big_text(vis, f'{SCENARIOS[sid][1]} #{rep}', 40, 0.7)
            big_text(vis, f'get ready {left:4.1f}s', 90, 1.2)
            for s in (3, 2, 1):
                if left <= s and s not in beeped:
                    beeped.add(s)
                    beep(880, 120)
            if left <= 0:
                state, t0 = 'rec', now
                tr.reset()
                beep(1320, 600)
                os.makedirs(os.path.join(out_dir, sid), exist_ok=True)
                base = os.path.join(out_dir, sid, f'{sid}_{pose}_{rep}')
                writer = cv2.VideoWriter(base + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'), 10.0,
                                         (frame.shape[1], frame.shape[0]))
                rec = {'base': base, 'n': 0, 'det': 0, 'lying': 0, 'confs': [], 'variants': {},
                       'confirmed_at': None, 'snap': None}
        elif state == 'rec':
            el = now - t0
            writer.write(frame)                  # 원본 저장 (나중에 다른 모델·설정으로 다시 판정 가능)
            rec['n'] += 1
            if fr.conf >= tr.person_conf:
                rec['det'] += 1
                rec['confs'].append(fr.conf)
                rec['variants'][fr.variant] = rec['variants'].get(fr.variant, 0) + 1
                if fr.frame_posture == 'lying':
                    rec['lying'] += 1
            if obs['lying_confirmed'] and rec['confirmed_at'] is None:
                rec['confirmed_at'] = round(el, 1)
            if rec['snap'] is None and el >= a.clip / 2:
                rec['snap'] = vis.copy()
            big_text(vis, f'REC {sid} #{rep}  {a.clip - el:4.1f}s  stay still', 40, 0.8, (0, 0, 255))
            if el >= a.clip:
                writer.release()
                writer = None
                beep(660, 150, 2)
                n = max(rec['n'], 1)
                row = {'scenario': sid, 'pose': pose, 'rep': rep, 'frames': rec['n'],
                       'detect_rate': round(rec['det'] / n, 2),
                       'lying_rate': round(rec['lying'] / n, 2),
                       'lying_confirmed': int(rec['confirmed_at'] is not None),
                       'confirmed_at_s': rec['confirmed_at'],
                       'median_conf': round(statistics.median(rec['confs']), 3) if rec['confs'] else 0.0,
                       'variants': ' '.join(f'{k}:{v}' for k, v in sorted(rec['variants'].items())),
                       'dist_m': a.dist, 'cam_h_m': a.cam_h, 'model': os.path.basename(a.model),
                       'note': a.note, 'time': datetime.now().strftime('%H:%M:%S')}
                results = [r for r in results if not (r['scenario'] == sid and r['rep'] == rep)] + [row]
                save_summary(out_dir, results)          # 촬영마다 저장 (중간에 꺼도 남음)
                cv2.imwrite(rec['base'] + '.jpg', rec['snap'] if rec['snap'] is not None else vis)
                print(f'  {sid}#{rep}: 사람 검출 {row["detect_rate"]:.0%}, 누움 프레임 {row["lying_rate"]:.0%}, '
                      f'누움 확정 {"O (" + str(row["confirmed_at_s"]) + "초)" if row["lying_confirmed"] else "X"}, '
                      f'conf 중앙 {row["median_conf"]}')
                last_done, idx, state = idx, idx + 1, 'wait'
                if idx < len(plan):
                    if plan[idx][0] != sid:
                        print(f'===== {sid} 끝. 다음 시나리오로 바꿀 준비 (카메라·자세) =====')
                    print(f'[다음] {SCENARIOS[plan[idx][0]][2]} (#{plan[idx][1]}) — SPACE')

        cv2.imshow('viewpoint_human', vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if state == 'wait':
            if k == ord(' '):
                state, t0, beeped = 'prep', now, set()
                print(f'[촬영] {sid}#{rep} — {a.prep:.0f}초 안에 자세 잡기')
            elif k == ord('r') and last_done is not None:
                idx = last_done
                print(f'[다시 찍기] {SCENARIOS[plan[idx][0]][2]} (#{plan[idx][1]}) — SPACE')
            elif k == ord('n'):
                print(f'[건너뜀] {sid}#{rep}')
                idx += 1
                if idx < len(plan):
                    print(f'[다음] {SCENARIOS[plan[idx][0]][2]} (#{plan[idx][1]}) — SPACE')

    if writer is not None:                 # 측정 도중 q: 그 촬영은 버림
        writer.release()
        os.remove(rec['base'] + '.mp4')
    cap.release()
    cv2.destroyAllWindows()
    if not results:
        print('저장된 촬영 없음')
        return
    print('\n===== 시나리오별 요약 =====')
    for s in sids:
        rs = [r for r in results if r['scenario'] == s]
        if rs:
            print(f'{s} {SCENARIOS[s][0]:5s} 사람 검출 {statistics.mean(r["detect_rate"] for r in rs):.0%} | '
                  f'누움 확정 {sum(r["lying_confirmed"] for r in rs)}/{len(rs)}')
    print(f'저장: {out_dir}')


if __name__ == '__main__':
    main()

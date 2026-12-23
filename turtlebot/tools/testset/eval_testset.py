"""시험 세트 기준 측정: 폴더 = 정답 라벨, 로봇과 같은 PoseDetector(회전 추론 포함)로 프레임 단위 평가.

    ..\\..\\.venv\\Scripts\\python eval_testset.py                                  # testset/ 전체, m 모델
    ..\\..\\.venv\\Scripts\\python eval_testset.py --models yolo26m-pose.pt yolo26x-pose.pt

지표 (라벨별)
  사람 라벨(lying_*, sitting, standing): 확정 검출률(conf>=0.55), 후보율(>=0.30), 자세 일치율(확정 + 프레임 자세 == 정답)
    lying_* 의 정답 자세는 lying. 실제 로봇은 2초 누적·시점 바꾸기를 하므로 프레임 단위 값은 '한 장만 봤을 때'의 하한
  사람 아님(empty, clutter): 오검출률(conf>=0.55), 누움 오판율(확정 + lying) → 오탐의 근거
결과: testset/results_<시각>.md (발표·결정 문서 5번에 붙임)
"""
import argparse
import glob
import os
import sys
from datetime import datetime

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'ros2_ws', 'src', 'tb3_vision'))
from tb3_vision.pose_core import PoseDetector  # noqa: E402

PERSON = {'lying_side': 'lying', 'lying_head': 'lying', 'lying_feet': 'lying', 'lying_diag': 'lying',
          'sitting': 'sitting', 'standing': 'standing'}
NOT_PERSON = ('empty', 'clutter')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=os.path.join(ROOT, 'testset'))
    ap.add_argument('--models', nargs='+', default=['yolo26m-pose.pt'])
    ap.add_argument('--model-dir', default=os.path.join(ROOT, 'figure_3d'))
    ap.add_argument('--device', default='0')
    a = ap.parse_args()
    out = [f'# 시험 세트 기준 측정 {datetime.now():%Y-%m-%d %H:%M}', '',
           '프레임 단위(한 장만 봤을 때). 로봇은 2초 누적·시점 바꾸기를 하므로 실제 판정보다 보수적인 값이다.', '']
    for m in a.models:
        det = PoseDetector(model=os.path.join(a.model_dir, m), device=a.device, rotate='fallback')
        out += [f'## {m}', '', '| 축척 | 라벨 | 장수 | 확정 검출 | 후보 | 자세 일치 / 누움 오판 |', '|---|---|---|---|---|---|']
        for scale in sorted(os.listdir(a.root)) if os.path.isdir(a.root) else []:
            for label in list(PERSON) + list(NOT_PERSON):
                files = sorted(glob.glob(os.path.join(a.root, scale, label, '*.jpg')))
                if not files:
                    continue
                sure = cand = match = 0
                for fp in files:
                    fr = det.infer(cv2.imread(fp))
                    sure += fr.conf >= 0.55
                    cand += fr.conf >= 0.30
                    want = PERSON.get(label, 'lying')       # 사람 아님 → 누움으로 잘못 본 비율
                    match += fr.conf >= 0.55 and fr.frame_posture == want
                n = len(files)
                out.append(f'| {scale} | {label} | {n} | {sure / n:.0%} | {cand / n:.0%} | {match / n:.0%} |')
                print(out[-1], flush=True)
        out.append('')
    p = os.path.join(a.root, f'results_{datetime.now():%Y%m%d_%H%M}.md')
    os.makedirs(a.root, exist_ok=True)
    with open(p, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out) + '\n')
    print('결과:', p)


if __name__ == '__main__':
    main()

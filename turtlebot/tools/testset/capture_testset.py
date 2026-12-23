"""시험 세트 촬영 (윈도우 웹캠, 12/13 설계 결정 1-2번). 라벨은 폴더 이름 = 정답이라 키포인트를 찍을 필요가 없다.

    ..\\..\\.venv\\Scripts\\python capture_testset.py --scale demo --tag d050_a --camera 1
    ..\\..\\.venv\\Scripts\\python capture_testset.py --scale product --tag d150_room2 --camera 1

축척 (step/design_decisions.md 1-2)
  demo    : 175mm 마네킹. 웹캠 렌즈를 바닥에서 약 10.7cm(시뮬 로봇 카메라 높이, 실물은 12/21 실측)에 수평으로
  product : 실제 사람(팀원). 카메라를 바닥에서 약 20cm 에 수평으로. 학습 없이 기준 측정만 (학습에 절대 쓰지 않음)
키 (창이 선택된 상태에서)
  1 lying_side  몸이 화면 가로        2 lying_head  머리가 카메라 쪽       3 lying_feet  발이 카메라 쪽
  4 lying_diag  대각선 누움           5 sitting     앉음                  6 standing    서 있음
  7 empty       사람 없음(빈 바닥)     8 clutter     사람 아님(옷 더미·쿠션·가방)
  SPACE 한 장 저장 / b 2초 동안 5장 / q 종료
같은 장면을 여러 장 찍기보다 거리·각도·배경·조명·옷을 바꿔 가며 찍는다 (비슷한 장면은 숫자만 늘림).
저장: testset/<scale>/<label>/<tag>_<번호>.jpg (저장소 밖 폴더를 원하면 --out)
"""
import argparse
import os
import time

import cv2

LABELS = ['lying_side', 'lying_head', 'lying_feet', 'lying_diag', 'sitting', 'standing', 'empty', 'clutter']
HERE = os.path.dirname(os.path.abspath(__file__))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scale', choices=['demo', 'product'], required=True)
    ap.add_argument('--tag', required=True, help='거리·장소 등 (예: d050_living)')
    ap.add_argument('--camera', type=int, default=1)
    ap.add_argument('--out', default=os.path.join(HERE, '..', '..', 'testset'))
    a = ap.parse_args()
    cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    label, counts = LABELS[0], {}

    def save(frame):
        d = os.path.join(a.out, a.scale, label)
        os.makedirs(d, exist_ok=True)
        n = len(os.listdir(d))
        p = os.path.join(d, f'{a.tag}_{n:04d}.jpg')
        cv2.imwrite(p, frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        counts[label] = counts.get(label, 0) + 1
        print(f'저장 {p}')

    while True:
        ok, frame = cap.read()
        if not ok:
            print('카메라 영상 없음')
            break
        vis = frame.copy()
        cv2.putText(vis, f'[{a.scale}] {label}  saved {counts.get(label, 0)}  (1-8 label, SPACE save, b burst, q quit)',
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow('testset', vis)
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if ord('1') <= k <= ord('8'):
            label = LABELS[k - ord('1')]
        elif k == ord(' '):
            save(frame)
        elif k == ord('b'):
            for _ in range(5):
                ok, frame = cap.read()
                if ok:
                    save(frame)
                time.sleep(0.4)
    cap.release()
    cv2.destroyAllWindows()
    print('이번 세션:', counts)


if __name__ == '__main__':
    main()

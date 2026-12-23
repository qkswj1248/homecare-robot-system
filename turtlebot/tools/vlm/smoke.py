"""VLM 스모크 시험 (vlm_ambiguity_plan.md 4·6절): JSON 형식, 마네킹 인식, 응답 시간, VRAM.

    python3 tools/vlm/smoke.py [--url http://127.0.0.1:8090] [--rounds 2] [--images crop|full|both] 이미지...
이미지 파일 이름으로 정답을 정한다: empty → 사람 없음, stand → standing, lying → lying, 그 밖 → 사람 있음(자세 모름).
--strip-top 52: tb3_vision 판정 화면 캡처의 위쪽 글자 띠(LYING 같은 답이 적혀 있음)를 잘라 낸다.
결과 한 줄씩 + 요약 (6절 기준과 비교). --out 에 CSV 저장.
"""
import argparse
import csv
import os
import statistics
import subprocess
import sys
import time

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '../../ros2_ws/src/tb3_core'))
from tb3_core.vlm_client import VlmClient  # noqa: E402


def expect_of(path):
    n = os.path.basename(path).lower()
    if 'empty' in n:
        return 'no', None
    if 'stand' in n:
        return 'yes', 'standing'
    if 'lying' in n or 'floor' in n:
        return 'yes', 'lying'
    return 'yes', None


def vram_mib():
    try:
        out = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,memory.total', '--format=csv,noheader,nounits'],
                             capture_output=True, text=True, timeout=5).stdout.split(',')
        return int(out[0]), int(out[1])
    except Exception:  # noqa: BLE001
        return None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('paths', nargs='+')
    ap.add_argument('--url', default='http://127.0.0.1:8090')
    ap.add_argument('--timeout', type=float, default=10.0, help='측정용이라 넉넉히 (로봇은 3초)')
    ap.add_argument('--rounds', type=int, default=2)
    ap.add_argument('--images', default='full', help='full / crop / both (박스가 없으면 full 과 같음)')
    ap.add_argument('--strip-top', type=int, default=0)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    c = VlmClient(a.url, timeout=a.timeout, images=a.images)
    rows, lat, bad = [], [], 0
    for r in range(a.rounds):
        for p in a.paths:
            img = cv2.imread(p)
            if img is None:
                print(f'읽기 실패: {p}')
                continue
            if a.strip_top:
                img = img[a.strip_top:]
            exp_person, exp_posture = expect_of(p)
            ans = c.ask(img)
            if ans is None:
                bad += 1
                print(f'[{r}] {os.path.basename(p):38s} 실패: {c.last_error}', flush=True)
                rows.append([r, p, exp_person, exp_posture, '', '', '', '', '', '', c.last_error])
                continue
            lat.append(ans.latency)
            ok_p = ans.person == exp_person
            ok_s = exp_posture is None or ans.posture == exp_posture
            mark = 'OK ' if ok_p and ok_s else 'XX '
            print(f'[{r}] {mark}{os.path.basename(p):38s} {ans.short()}  {ans.latency:.2f}s', flush=True)
            rows.append([r, p, exp_person, exp_posture, ans.person, ans.posture, ans.surface, ans.occluded_by,
                         ans.look_from, ans.latency, ''])
    used, total = vram_mib()
    n = len(rows)
    ok_rows = [x for x in rows if x[4]]
    person_imgs = [x for x in ok_rows if x[2] == 'yes']
    person_yes = sum(1 for x in person_imgs if x[4] == 'yes')
    empty_imgs = [x for x in ok_rows if x[2] == 'no']
    empty_no = sum(1 for x in empty_imgs if x[4] == 'no')
    post = [x for x in ok_rows if x[3]]
    post_ok = sum(1 for x in post if x[5] == x[3])
    print('\n== 요약')
    if lat:
        print(f'응답 시간: 중앙값 {statistics.median(lat):.2f}s, 최대 {max(lat):.2f}s ({len(lat)}회)  [기준: 중앙값 3초 이하]')
    print(f'형식 위반·실패: {bad}/{n}  [기준: 20회 중 0회]')
    if person_imgs:
        print(f'사람(마네킹) 인식 person=yes: {person_yes}/{len(person_imgs)}  [기준: 10장 중 8장 이상]')
    if empty_imgs:
        print(f'빈 장면 person=no: {empty_no}/{len(empty_imgs)}')
    if post:
        print(f'자세 일치: {post_ok}/{len(post)}')
    if used is not None:
        print(f'VRAM 지금 사용: {used} / {total} MiB  [기준: YOLO+VLM 합계 5.5GB(≈5632MiB) 이하]')
    if a.out:
        with open(a.out, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['round', 'path', 'exp_person', 'exp_posture', 'person', 'posture', 'surface', 'occluded_by',
                        'look_from', 'latency', 'error'])
            w.writerows(rows)
        print(f'CSV: {a.out}')


if __name__ == '__main__':
    main()

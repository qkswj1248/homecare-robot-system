"""YOLO 단독 vs YOLO+VLM 인식 성능 비교 (capture.py 로 찍은 정답 있는 장면). tools/vlm/compare/README.md

    bash tools/vlm/serve.sh start
    python3 tools/vlm/compare/evaluate.py <사진 폴더> [결과 폴더]
    python3 tools/vlm/compare/evaluate.py --rescore <결과 폴더>    # results.csv 의 YOLO·VLM 답으로 판정만 다시

한 장(정지한 로봇이 본 한 시점) 단위로 아래 네 방법의 '넘어짐' 판정을 정답과 비교한다.
  A  YOLO 단독        : YOLO 확정(conf>=0.55) + 자세 lying  (지금 정책의 누움 확정)
  B  YOLO+VLM (설계)  : A 이거나, 정책이 멈춰 보는데 YOLO 가 누움을 확정 못 한 장면(VLM 호출)에서
                        VLM 이 person=yes, posture=lying, surface=floor|unclear
  B' B 의 신고 상한   : B 의 VLM 호출 장면에서 person=yes, surface=floor|unclear 이면 최종 판단이
                        suspected 로 올림 (policy.final_call 의 vlm_person_on_floor)
  C  YOLO+VLM (후보 확장, 12/19 반영): B 의 호출 조건에 '후보 0.30~0.55 + sitting/unknown + 박스 안 잘림' 추가
                        (policy.decide 의 vlm_candidate_stop). VLM 이 아니라고 하면 그 자리를 거둠 = B 와 같은 판정
  C' C 의 신고 상한
  R1 VLM 단독(참고)   : 모든 장면에 VLM. person=yes, posture=lying, surface=floor|unclear
  R2 항상 VLM(참고)   : A 또는 R1. 'VLM 호출 조건이 좁아서 놓치는 것'이 얼마나 되는지
VLM 호출 조건(B)은 policy.decide 순찰 분기와 같다:
  lying_hint   = conf>=0.30 이고 자세 lying
  floor_unclear= conf>=0.55 이고 자세 sitting/unknown 이고 박스가 화면 아래 끝에 안 잘림
  그리고 YOLO 가 이미 누움 확정(A)이면 부르지 않음
"""
import csv
import json
import os
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2

from tb3_core.vlm_client import VlmClient
from tb3_vision.pose_core import PoseDetector

CAND, SURE = 0.30, 0.55


def yolo_row(det, img):
    fr = det.infer(img)
    h = img.shape[0]
    cut = bool(fr.box) and fr.box[3] >= h - 2
    return dict(y_conf=round(fr.conf, 3), y_posture=fr.frame_posture if fr.conf >= CAND else 'none',
                y_cut=cut, y_ms=round(fr.infer_ms, 1), box=fr.box)


def decide(r):
    a = r['y_conf'] >= SURE and r['y_posture'] == 'lying'
    lying_hint = r['y_conf'] >= CAND and r['y_posture'] == 'lying'
    floor_unclear = r['y_conf'] >= SURE and r['y_posture'] in ('sitting', 'unknown') and not r['y_cut']
    call = (lying_hint or floor_unclear) and not a
    cand_unclear = CAND <= r['y_conf'] < SURE and r['y_posture'] in ('sitting', 'unknown') and not r['y_cut']
    call_c = (lying_hint or floor_unclear or cand_unclear) and not a
    ok = r['v_ok']
    v_lying = ok and r['v_person'] == 'yes' and r['v_posture'] == 'lying' and r['v_surface'] in ('floor', 'unclear')
    v_floor = ok and r['v_person'] == 'yes' and r['v_surface'] in ('floor', 'unclear')
    return dict(A=a, B=a or (call and v_lying), B2=a or (call and v_floor), C=a or (call_c and v_lying),
                C2=a or (call_c and v_floor), R1=v_lying, R2=a or v_lying, vlm_called=call, vlm_called_c=call_c)


def rescore(out):
    rows = list(csv.DictReader(open(out / 'results.csv')))
    for r in rows:
        r['y_conf'], r['v_sec'], r['y_ms'] = float(r['y_conf']), float(r['v_sec']), float(r['y_ms'])
        r['y_cut'], r['v_ok'] = r['y_cut'] == 'True', r['v_ok'] == 'True'
        r.update(decide(r))
    with open(out / 'results.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / 'summary.md').write_text(summary(rows))
    print(summary(rows))


def main():
    if sys.argv[1] == '--rescore':
        return rescore(Path(sys.argv[2]).expanduser())
    src = Path(sys.argv[1]).expanduser()
    out = Path(sys.argv[2] if len(sys.argv) > 2 else src / 'result').expanduser()
    out.mkdir(parents=True, exist_ok=True)
    labels = json.loads((src / 'labels.json').read_text())
    det = PoseDetector(model=os.path.expanduser('~/tb3_models/yolo26m-pose.pt'), imgsz=640, device='0',
                       rotate='fallback')
    det.warmup()
    vlm = VlmClient(timeout=10.0, images='full')     # 측정이라 넉넉히. 3초 초과 건수는 따로 셈
    rows = []
    for i, (fn, lab) in enumerate(sorted(labels.items())):
        img = cv2.imread(str(src / fn))
        r = dict(file=fn, gt=lab['gt'], pose=lab['pose'] or 'empty', theta=lab['theta'], d=lab['d'],
                 occl=lab['occl'])
        r.update(yolo_row(det, img))
        t = time.monotonic()
        a = vlm.ask(img, r['box'], (img.shape[1], img.shape[0]))
        r['v_ok'] = a is not None
        r['v_err'] = '' if a else vlm.last_error
        r['v_sec'] = round(a.latency if a else time.monotonic() - t, 2)
        for k in ('person', 'posture', 'surface', 'occluded_by', 'look_from'):
            r['v_' + k] = getattr(a, k) if a else ''
        r.pop('box')
        r.update(decide(r))
        rows.append(r)
        print(f"[{i + 1}/{len(labels)}] {fn}: YOLO {r['y_conf']:.2f} {r['y_posture']} | VLM {r['v_person']}/"
              f"{r['v_posture']}/{r['v_surface']}/{r['v_occluded_by']} {r['v_sec']}s | A={r['A']:d} B={r['B']:d}",
              flush=True)
    with open(out / 'results.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / 'summary.md').write_text(summary(rows))
    print(summary(rows))


def rate(rs, key):
    return sum(r[key] for r in rs), len(rs)


def fmt(n, d):
    return f'{n}/{d} ({100 * n / d:.0f}%)' if d else '-'


def summary(rows):
    # 완전 가림은 사람이 있든 없든 사진이 같다(바이트까지 같음) → 한 장으로는 어떤 방법도 못 가린다. 따로 본다
    full = [r for r in rows if r['occl'] == 'full']
    rows_all, rows = rows, [r for r in rows if r['occl'] != 'full']
    pos = [r for r in rows if r['gt'] == 'fallen']
    neg = [r for r in rows if r['gt'] == 'not_fallen']
    people = [r for r in rows if r['pose'] != 'empty']
    L = ['## 전체 (완전 가림 제외)', '', '| 방법 | 넘어짐 검출 (재현율) | 오경보 (넘어지지 않은 장면) | VLM 호출 |', '|---|---|---|---|']
    names = {'A': 'A YOLO 단독', 'B': 'B YOLO+VLM (12/19 첫 설계: 애매할 때만)', 'B2': "B' 같은 호출 + 최종 판단 신고 상한",
             'C': 'C YOLO+VLM (후보 확장, 지금 코드)', 'C2': "C' 같은 호출 + 최종 판단 신고 상한",
             'R1': 'R1 VLM 단독 (참고)', 'R2': 'R2 YOLO 또는 VLM, 매 장 호출 (참고)'}
    calls = {'A': '0', 'B': fmt(*rate(rows, 'vlm_called')), 'B2': fmt(*rate(rows, 'vlm_called')),
             'C': fmt(*rate(rows, 'vlm_called_c')), 'C2': fmt(*rate(rows, 'vlm_called_c')),
             'R1': f'{len(rows)}/{len(rows)}', 'R2': f'{len(rows)}/{len(rows)}'}
    for k, name in names.items():
        L.append(f'| {name} | {fmt(*rate(pos, k))} | {fmt(*rate(neg, k))} | {calls[k]} |')
    L += ['', '## 사람 인식 (사람 있는 장면)', '', '| | 넘어진 사람 | 서 있는 사람 |', '|---|---|---|']
    for name, f in (('YOLO 후보 conf≥0.30', lambda r: r['y_conf'] >= CAND),
                    ('YOLO 확정 conf≥0.55', lambda r: r['y_conf'] >= SURE),
                    ('VLM person=yes', lambda r: r['v_person'] == 'yes')):
        a = [r for r in people if r['gt'] == 'fallen']
        b = [r for r in people if r['gt'] == 'not_fallen']
        L.append(f'| {name} | {fmt(sum(map(f, a)), len(a))} | {fmt(sum(map(f, b)), len(b))} |')
    empty = [r for r in rows if r['pose'] == 'empty']
    L.append(f"\n빈 장면 {len(empty)}장: YOLO 후보 {sum(r['y_conf'] >= CAND for r in empty)}, "
             f"VLM person=yes {sum(r['v_person'] == 'yes' for r in empty)}")
    L += ['', f'완전 가림 {len(full)}장(사람 4, 빈 상자 2)의 VLM 답: ' +
          ', '.join(sorted({f"{r['v_person']}/{r['v_occluded_by']}" for r in full})) +
          '. 사람이 있어도 없어도 같은 사진이라 판정 대상이 아니다. 대신 VLM 이 가려짐을 말하면 정책이 다시 보기를 1번 더 한다.']
    for title, key in (('가림별', 'occl'), ('자세별', 'pose'), ('몸 방향별 (θ, 0=머리가 카메라 쪽)', 'theta'),
                       ('거리별 (m)', 'd')):
        L += ['', f'## 넘어짐 검출: {title}', '', '| | 장수 | A YOLO | B 첫 설계 | B\' 신고 상한 | C 후보 확장 | C\' 신고 상한 | R1 VLM | R2 매 장 |',
              '|---|---|---|---|---|---|---|---|---|']
        g = defaultdict(list)
        for r in pos + [r for r in full if r['gt'] == 'fallen']:
            g[r[key]].append(r)
        for v in sorted(g, key=str):
            rs = g[v]
            L.append(f'| {v} | {len(rs)} | ' + ' | '.join(f'{100 * rate(rs, k)[0] / len(rs):.0f}%'
                                                          for k in ('A', 'B', 'B2', 'C', 'C2', 'R1', 'R2')) + ' |')
    rows = rows_all
    ok = [r for r in rows if r['v_ok']]
    lat = sorted(r['v_sec'] for r in ok)
    yms = sorted(r['y_ms'] for r in rows)
    L += ['', '## 비용', '',
          f'- VLM 응답: {len(ok)}/{len(rows)} 정상, 형식 위반·오류 {len(rows) - len(ok)}, '
          f'중앙값 {lat[len(lat) // 2]:.2f}s, 최대 {lat[-1]:.2f}s, 3초 초과 {sum(x > 3 for x in lat)}',
          f'- YOLO 추론(회전 포함): 중앙값 {yms[len(yms) // 2]:.0f}ms',
          '', '## 판정이 갈린 장면', '', '| 파일 | 정답 | YOLO | VLM (person/posture/surface/occluded) | A | B | C | R2 |', '|---|---|---|---|---|---|---|---|']
    for r in rows:
        if r['occl'] != 'full' and (r['A'] != r['C'] or r['A'] != r['R2'] or (r['gt'] == 'fallen') != r['C']):
            L.append(f"| {r['file'][:-4]} | {r['gt']} | {r['y_conf']:.2f} {r['y_posture']} | {r['v_person']}/"
                     f"{r['v_posture']}/{r['v_surface']}/{r['v_occluded_by']} | {r['A']:d} | {r['B']:d} | {r['C']:d} | {r['R2']:d} |")
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    main()

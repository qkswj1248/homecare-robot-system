"""3D 프린트 마네킹 실물 인식 성능 측정 (웹캠, YOLO Pose + 회전 추론).

한 '장면'(예: 누운 자세 50cm)을 N초 동안 찍으며 프레임마다 판정값을 기록하고 요약한다.
판정 기준은 CLAUDE.md 비전 항목과 같다.
  - 사람 검출: conf >= --person-conf (기본 0.55) / 후보: conf >= --cand-conf (기본 0.30, 순찰 중 '멈춰서 볼' 기준)
  - 누움 주 판정: 몸통 축(어깨 중심→엉덩이 중심)이 수평에서 --torso-deg(기본 35°) 이내
  - 누움 보조: bbox W/H > 1.25
  - 사진 유효: 코 + 눈 1개 이상 + 귀 1개 이상 키포인트 conf >= 0.5

회전 추론 (--rotate)
  COCO 로 학습된 YOLO Pose 는 '가로로 누운 사람'을 잘 못 찾는다(학습 데이터 대부분이 서 있는 사람).
  그래서 원본 + 시계 90° + 반시계 90° 세 장을 추론하고 conf 가 가장 높은 결과를 고른다.
  고른 결과의 bbox·키포인트는 원본 좌표로 되돌려서, 몸통 각도 판정은 항상 원본 기준 하나의 규칙으로 한다.
    always   : 매 프레임 3장 (측정용, 기본)
    fallback : 원본이 --person-conf 미만일 때만 회전 (실사용 후보, 비용 절약)
    off      : 원본만 (회전 전 성능과 비교용)

사용 (프로젝트 루트에서):
  .venv/Scripts/python figure_3d/measure_figure.py --peek                # 카메라별 한 장씩 저장
  .venv/Scripts/python figure_3d/measure_figure.py --camera 1 --suite      # 장면 안내 따라 차례로 측정
  .venv/Scripts/python figure_3d/measure_figure.py --camera 1 --label lying_50cm --expect lying
  .venv/Scripts/python figure_3d/measure_figure.py --replay figure_3d/runs/<session>   # 저장된 원본 프레임 재분석
결과: figure_3d/runs/<session>/<label>/ (frames.csv, raw_*.jpg, vis_*.jpg), figure_3d/runs/<session>/summary.csv
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics
import time

import cv2
import numpy as np
from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "runs")
# COCO 17 키포인트 인덱스
NOSE, LEYE, REYE, LEAR, REAR = 0, 1, 2, 3, 4
LSHO, RSHO, LHIP, RHIP = 5, 6, 11, 12
KP_OK = 0.5
SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 1), (0, 2), (1, 3), (2, 4)]

# 장면 목록 (--suite). 창에는 한글이 안 나와서 안내는 영어, 콘솔에는 한글
SUITE = [
    ("empty",               "none",    "Remove the figure (empty scene)",          "마네킹 치우고 빈 장면"),
    ("stand_50cm",          "upright", "STANDING, 50cm, facing camera",            "선 자세, 50cm, 정면"),
    ("lying_side_headL_50cm", "lying", "LYING across view, head LEFT, 50cm",       "누움, 몸이 화면 가로, 머리 왼쪽, 50cm"),
    ("lying_side_headR_50cm", "lying", "LYING across view, head RIGHT, 50cm",      "누움, 몸이 화면 가로, 머리 오른쪽, 50cm"),
    ("lying_side_headL_30cm", "lying", "LYING across view, head LEFT, 30cm",       "누움, 몸이 화면 가로, 머리 왼쪽, 30cm"),
    ("lying_side_headL_70cm", "lying", "LYING across view, head LEFT, 70cm",       "누움, 몸이 화면 가로, 머리 왼쪽, 70cm"),
    ("lying_diag45_50cm",   "lying",   "LYING diagonal (45deg to camera), 50cm",   "누움, 카메라에 대각선 45°, 50cm"),
    ("lying_headtoward_50cm", "lying", "LYING, head toward camera, 50cm",          "누움, 머리가 카메라 쪽, 50cm"),
    ("lying_feettoward_50cm", "lying", "LYING, feet toward camera, 50cm",          "누움, 발이 카메라 쪽, 50cm"),
]


def open_cam(idx):
    cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)  # 윈도우: DSHOW 가 MSMF 보다 여는 속도가 빠르고 안정적
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap


def peek(max_idx=3):
    os.makedirs(RUNS, exist_ok=True)
    for i in range(max_idx):
        cap = open_cam(i)
        if not cap.isOpened():
            print(f"camera {i}: 없음")
            continue
        for _ in range(15):  # 자동노출 안정화
            ok, frame = cap.read()
        cap.release()
        if not ok:
            print(f"camera {i}: 열렸지만 프레임 없음")
            continue
        p = os.path.join(RUNS, f"peek_cam{i}.jpg")
        cv2.imwrite(p, frame)
        print(f"camera {i}: {frame.shape[1]}x{frame.shape[0]} → {p}")


# ---------------------------------------------------------------- 회전 추론
def unrotate(pts, variant, W, H):
    """회전 영상의 점 (N,2) → 원본 좌표. W,H 는 원본 크기.
    시계 90°:  원본 (x,y) → 회전 (H-y, x)   ⇒ 역변환 x = v, y = H - u
    반시계 90°: 원본 (x,y) → 회전 (y, W-x)   ⇒ 역변환 x = W - v, y = u
    """
    u, v = pts[:, 0], pts[:, 1]
    if variant == "cw":
        return np.stack([v, H - u], axis=1)
    if variant == "ccw":
        return np.stack([W - v, u], axis=1)
    return pts


def best_person(res):
    """한 결과에서 conf 최고인 사람 (conf, xyxy(2,2), kc(17), kx(17,2)) 또는 None."""
    if len(res.boxes) == 0:
        return None
    i = int(np.argmax(res.boxes.conf.cpu().numpy()))
    return (float(res.boxes.conf[i]), res.boxes.xyxy[i].cpu().numpy().reshape(2, 2),
            res.keypoints.conf[i].cpu().numpy(), res.keypoints.xy[i].cpu().numpy())


def rotate_infer(model, frame, a):
    """원본/시계/반시계 추론 → conf 최고 결과를 원본 좌표로. 반환 (det | None, {variant: conf}, ms)."""
    H, W = frame.shape[:2]
    variants = [("orig", frame)]
    t0 = time.perf_counter()
    res0 = model.predict(frame, imgsz=a.imgsz, conf=a.show_conf, device=a.device, verbose=False)[0]
    cands = {"orig": best_person(res0)}
    need_rot = a.rotate == "always" or (a.rotate == "fallback" and
                                        (cands["orig"] is None or cands["orig"][0] < a.person_conf))
    if need_rot:
        for name, code in (("cw", cv2.ROTATE_90_CLOCKWISE), ("ccw", cv2.ROTATE_90_COUNTERCLOCKWISE)):
            r = model.predict(cv2.rotate(frame, code), imgsz=a.imgsz, conf=a.show_conf, device=a.device,
                              verbose=False)[0]
            cands[name] = best_person(r)
    ms = (time.perf_counter() - t0) * 1000
    confs = {k: (v[0] if v else 0.0) for k, v in cands.items()}
    name = max(confs, key=confs.get)
    if cands[name] is None:
        return None, confs, ms
    conf, box, kc, kx = cands[name]
    box = unrotate(box, name, W, H)
    box = np.array([box[:, 0].min(), box[:, 1].min(), box[:, 0].max(), box[:, 1].max()])
    return {"variant": name, "conf": conf, "box": box, "kc": kc, "kx": unrotate(kx, name, W, H)}, confs, ms


def analyze(det, confs, a):
    r = {"conf": 0.0, "variant": "", "conf_orig": round(confs.get("orig", 0.0), 3),
         "conf_cw": round(confs.get("cw", 0.0), 3), "conf_ccw": round(confs.get("ccw", 0.0), 3),
         "candidate": False, "detected": False, "kps": 0, "aspect": None, "torso_deg": None,
         "lying_torso": None, "lying_aspect": None, "lying": None, "face_ok": False, "face": ""}
    if det is None:
        return r
    kc, kx, (x1, y1, x2, y2) = det["kc"], det["kx"], det["box"]
    aspect = (x2 - x1) / max(y2 - y1, 1.0)
    r.update(conf=round(det["conf"], 3), variant=det["variant"], candidate=det["conf"] >= a.cand_conf,
             detected=det["conf"] >= a.person_conf, kps=int((kc >= KP_OK).sum()), aspect=round(float(aspect), 3))

    def center(i, j):  # 양쪽 중 보이는 점만으로 중심
        pts = [kx[k] for k in (i, j) if kc[k] >= KP_OK]
        return np.mean(pts, axis=0) if pts else None
    sh, hp = center(LSHO, RSHO), center(LHIP, RHIP)
    if sh is not None and hp is not None:
        dx, dy = sh - hp
        ang = math.degrees(math.atan2(abs(dy), abs(dx)))  # 0° = 수평, 90° = 수직
        r["torso_deg"] = round(ang, 1)
        r["lying_torso"] = ang <= a.torso_deg
    r["lying_aspect"] = bool(aspect > 1.25)
    r["lying"] = r["lying_torso"] if r["lying_torso"] is not None else r["lying_aspect"]
    r["face_ok"] = bool(kc[NOSE] >= KP_OK and max(kc[LEYE], kc[REYE]) >= KP_OK and max(kc[LEAR], kc[REAR]) >= KP_OK)
    r["face"] = " ".join(f"{n}:{kc[k]:.2f}" for n, k in
                         (("N", NOSE), ("LE", LEYE), ("RE", REYE), ("LEar", LEAR), ("REar", REAR)))
    return r


def draw(frame, det, r, ms):
    vis = frame.copy()
    if det is not None:
        x1, y1, x2, y2 = det["box"].astype(int)
        col = (0, 220, 0) if r["detected"] else ((0, 200, 255) if r["candidate"] else (0, 80, 255))
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
        cv2.putText(vis, f"{r['conf']:.2f} [{r['variant']}]", (x1, max(y1 - 6, 60)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 2, cv2.LINE_AA)
        kc, kx = det["kc"], det["kx"].astype(int)
        for i, j in SKELETON:
            if kc[i] >= KP_OK and kc[j] >= KP_OK:
                cv2.line(vis, tuple(kx[i]), tuple(kx[j]), (255, 160, 0), 2, cv2.LINE_AA)
        for k in range(17):
            if kc[k] >= KP_OK:
                cv2.circle(vis, tuple(kx[k]), 4, (0, 255, 0) if k <= 4 else (255, 80, 255), -1)
    if det is None:
        l1, col = "NO DETECTION", (0, 80, 255)
    else:
        pose = {True: "LYING", False: "UPRIGHT", None: "?"}[r["lying"]]
        state = "DETECT" if r["detected"] else ("CANDIDATE" if r["candidate"] else "LOW")
        l1 = f"{state} {r['conf']:.2f} | kps {r['kps']}/17 | W/H {r['aspect']:.2f} | torso {r['torso_deg']} -> {pose}"
        col = (0, 220, 0) if r["detected"] else (0, 200, 255)
    l2 = f"orig {r['conf_orig']:.2f} cw {r['conf_cw']:.2f} ccw {r['conf_ccw']:.2f} | face {'OK' if r['face_ok'] else '--'} | {ms:.0f}ms"
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 50), (18, 20, 24), -1)
    cv2.putText(vis, l1, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 1, cv2.LINE_AA)
    cv2.putText(vis, l2, (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
    return vis


def process(model, frame, a):
    det, confs, ms = rotate_infer(model, frame, a)
    r = analyze(det, confs, a)
    r["ms"] = round(ms, 1)
    return r, draw(frame, det, r, ms)


# ---------------------------------------------------------------- 요약·저장
def summarize(rows, a, label, expect, seconds):
    n = len(rows)
    med = lambda xs: round(statistics.median(xs), 3) if xs else None  # noqa: E731
    det = [r for r in rows if r["detected"]]
    torso = [r["torso_deg"] for r in det if r["torso_deg"] is not None]
    s = {
        "session": a.session, "label": label, "expect": expect, "rotate": a.rotate, "frames": n,
        "fps": round(n / seconds, 1) if seconds else None, "infer_ms_median": med([r["ms"] for r in rows]),
        "conf_median": med([r["conf"] for r in rows]),
        "conf_orig_median": med([r["conf_orig"] for r in rows]),
        "conf_rot_median": med([max(r["conf_cw"], r["conf_ccw"]) for r in rows]),
        "candidate_rate": round(sum(r["candidate"] for r in rows) / n, 3),
        "detect_rate": round(len(det) / n, 3),
        "detect_rate_orig_only": round(sum(r["conf_orig"] >= a.person_conf for r in rows) / n, 3),
        "picked_rot_rate": round(sum(r["variant"] in ("cw", "ccw") for r in det) / len(det), 3) if det else None,
        "kps_median": med([r["kps"] for r in det]),
        "aspect_median": med([r["aspect"] for r in det]),
        "torso_deg_median": med(torso),
        "lying_rate": round(sum(1 for r in det if r["lying"]) / len(det), 3) if det else None,
        "face_ok_rate": round(sum(1 for r in det if r["face_ok"]) / len(det), 3) if det else None,
        "correct_rate": None,
    }
    if expect == "none":
        s["correct_rate"] = round(sum(1 for r in rows if not r["detected"]) / n, 3)
    elif expect in ("upright", "lying"):
        want = expect == "lying"
        s["correct_rate"] = round(sum(1 for r in rows if r["detected"] and r["lying"] == want) / n, 3)
    return s


def save(out_dir, rows, frames, viss, summ):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    order = sorted(range(len(rows)), key=lambda i: rows[i]["conf"])
    for name, i in (("worst", order[0]), ("median", order[len(order) // 2]), ("best", order[-1])):
        cv2.imwrite(os.path.join(out_dir, f"raw_{name}.jpg"), frames[i])  # 재분석용 원본
        cv2.imwrite(os.path.join(out_dir, f"vis_{name}.jpg"), viss[i])
    # 재분석용 원본 프레임 (1초에 약 2장 간격으로)
    step = max(1, len(frames) // 20)
    for k, i in enumerate(range(0, len(frames), step)):
        cv2.imwrite(os.path.join(out_dir, f"raw_{k:02d}.jpg"), frames[i])
    sp = os.path.join(os.path.dirname(out_dir), "summary.csv")
    new = not os.path.exists(sp)
    with open(sp, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summ.keys()))
        if new:
            w.writeheader()
        w.writerow(summ)
    print(json.dumps(summ, ensure_ascii=False))


# ---------------------------------------------------------------- 실행 모드
def banner(vis, text, color):
    h = vis.shape[0]
    cv2.rectangle(vis, (0, h - 46), (vis.shape[1], h), (18, 20, 24), -1)
    cv2.putText(vis, text, (8, h - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return vis


def record(cap, model, a, label, seconds, win):
    """seconds 동안 측정. 반환 (rows, frames, viss) — q 로 중단하면 None."""
    rows, frames, viss = [], [], []
    t_end = time.time() + seconds
    while time.time() < t_end:
        ok, frame = cap.read()
        if not ok:
            break
        r, vis = process(model, frame, a)
        rows.append(r)
        frames.append(frame)
        viss.append(vis.copy())
        if win:
            banner(vis, f"REC {label}  {t_end - time.time():4.1f}s left", (0, 0, 255))
            cv2.imshow(win, vis)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                return None
    return rows, frames, viss


def replay(model, a):
    """저장된 세션의 raw_NN.jpg 를 현재 설정(--rotate 등)으로 재분석."""
    expect_of = {s[0]: s[1] for s in SUITE}
    for d in sorted(glob.glob(os.path.join(a.replay, "*", ""))):
        label = os.path.basename(os.path.dirname(d))
        files = sorted(glob.glob(os.path.join(d, "raw_[0-9][0-9].jpg")))
        if not files:
            continue
        rows = [process(model, cv2.imread(f), a)[0] for f in files]
        s = summarize(rows, a, label, expect_of.get(label), None)
        keys = ["label", "rotate", "frames", "conf_orig_median", "conf_rot_median", "candidate_rate",
                "detect_rate", "detect_rate_orig_only", "lying_rate", "correct_rate"]
        print(json.dumps({k: s[k] for k in keys}, ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--peek", action="store_true", help="카메라 0~2 한 장씩 저장하고 종료")
    ap.add_argument("--suite", action="store_true", help="SUITE 장면을 차례로 안내하며 측정 (SPACE=측정, n=건너뜀, q=종료)")
    ap.add_argument("--replay", default=None, help="저장된 세션 폴더를 재분석")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--label", default="test")
    ap.add_argument("--expect", choices=["upright", "lying", "none"], default=None)
    ap.add_argument("--seconds", type=float, default=10.0)
    ap.add_argument("--model", default=os.path.join(HERE, "yolo26n-pose.pt"))
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--rotate", choices=["always", "fallback", "off"], default="always")
    ap.add_argument("--show-conf", type=float, default=0.10, help="모델에 넘기는 최소 conf (기록용)")
    ap.add_argument("--cand-conf", type=float, default=0.30)
    ap.add_argument("--person-conf", type=float, default=0.55)
    ap.add_argument("--torso-deg", type=float, default=35.0)
    ap.add_argument("--device", default="0", help="0 = 첫 GPU, cpu = CPU")
    ap.add_argument("--no-window", action="store_true")
    a = ap.parse_args()
    a.session = time.strftime("%Y%m%d-%H%M%S")

    if a.peek:
        peek()
        return
    model = YOLO(a.model)
    if a.replay:
        replay(model, a)
        return

    cap = open_cam(a.camera)
    if not cap.isOpened():
        raise SystemExit(f"카메라 {a.camera} 를 열 수 없음")
    for _ in range(15):
        cap.read()
    ok, frame = cap.read()
    model.predict(frame, imgsz=a.imgsz, device=a.device, verbose=False)  # GPU 워밍업 (첫 추론은 느림)
    win = None if a.no_window else "measure_figure"
    sess_dir = os.path.join(RUNS, a.session)
    print(f"세션 폴더: {sess_dir}  (rotate={a.rotate})")

    scenes = SUITE if a.suite else [(a.label, a.expect, a.label, a.label)]
    if a.suite:
        print("카메라를 로봇 눈높이(바닥에서 10~20cm)로 낮추고 수평으로 두세요.")
    for i, (label, expect, en, ko) in enumerate(scenes, 1):
        if a.suite:
            print(f"\n[{i}/{len(scenes)}] {ko}  → 자리 잡으면 창에서 SPACE (n=건너뜀, q=종료)")
            action = None
            while action is None:  # 미리보기: 판정값 보면서 위치 조정
                ok, frame = cap.read()
                if not ok:
                    break
                _, vis = process(model, frame, a)
                banner(vis, f"[{i}/{len(scenes)}] {en}", (0, 230, 255))
                cv2.putText(vis, "SPACE: record   n: skip   q: quit", (8, vis.shape[0] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
                cv2.imshow(win, vis)
                action = {ord(" "): "rec", ord("n"): "skip", ord("q"): "quit"}.get(cv2.waitKey(1) & 0xFF)
            if action == "quit":
                break
            if action == "skip":
                print("  건너뜀")
                continue
        got = record(cap, model, a, label, a.seconds, win)
        if got is None:
            break
        if got[0]:
            save(os.path.join(sess_dir, label), got[0], got[1], got[2],
                 summarize(got[0], a, label, expect, a.seconds))
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

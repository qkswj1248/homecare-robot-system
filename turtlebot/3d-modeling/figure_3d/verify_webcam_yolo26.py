"""
Bambu Lab 3D 출력물 실물 검증용 노트북 웹캠 / RealSense(UVC) 테스트 스크립트
사용법:
  python verify_webcam_yolo26.py
  python verify_webcam_yolo26.py --camera 1 --model yolo26n-pose.pt
키 조작:
  [s] 현재 프레임(키포인트 포함) 스냅샷 저장
  [q] 종료
"""
import argparse
import time
import cv2
import numpy as np
from ultralytics import YOLO

FACE_NAMES = ["Nose", "LEye", "REye", "LEar", "REar"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, default=0, help="웹캠 인덱스 (기본 0)")
    parser.add_argument("--model", type=str, default="yolo26n-pose.pt", help="모델 경로")
    parser.add_argument("--conf", type=float, default=0.15, help="표시 최소 confidence")
    args = parser.parse_args()

    model = YOLO(args.model)
    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise RuntimeError(f"카메라 {args.camera}를 열 수 없습니다.")

    print("실물 검증 시작: [s] 스냅샷 저장, [q] 종료")
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        res = model.predict(frame, conf=args.conf, verbose=False)[0]
        vis = res.plot()

        if len(res.boxes) > 0:
            idx = int(np.argmax(res.boxes.conf.cpu().numpy()))
            conf = float(res.boxes.conf[idx])
            box = res.boxes.xyxy[idx].cpu().numpy()
            w, h = box[2] - box[0], box[3] - box[1]
            aspect = w / max(h, 1.0)
            kpc = res.keypoints.conf[idx].cpu().numpy()
            nkps = int((kpc >= 0.5).sum())
            face_info = " ".join([f"{FACE_NAMES[i]}:{kpc[i]:.2f}" for i in range(5)])
            posture = "FALLEN(horiz)" if aspect > 1.25 else "STANDING"
            line1 = f"Conf: {conf:.3f} | KPs(>=0.5): {nkps}/17 | Aspect(W/H): {aspect:.2f} [{posture}]"
            line2 = f"Face KPs: {face_info}"
            color = (0, 230, 0) if conf >= 0.90 else ((0, 200, 255) if conf >= 0.75 else (0, 80, 255))
        else:
            line1 = "NO DETECTION"
            line2 = "Tip: check lighting / background contrast / distance (30~60cm)"
            color = (0, 80, 255)

        cv2.rectangle(vis, (0, 0), (640, 56), (18, 20, 24), -1)
        cv2.putText(vis, line1, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 1, cv2.LINE_AA)
        cv2.putText(vis, line2, (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (230, 230, 230), 1, cv2.LINE_AA)

        cv2.imshow("YOLO26n-Pose Real Print Verification", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("s"):
            fname = f"webcam_verify_{int(time.time())}.jpg"
            cv2.imwrite(fname, vis)
            print(f"저장됨: {fname} | {line1} | {line2}")

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

"""비전 노드: 카메라 영상 → YOLO Pose(회전 추론) → 시간 누적 자세 판정 → /person_observation (JSON).

    ros2 launch tb3_vision vision.launch.py                         # config/vision.yaml (Gazebo 카메라)
    ros2 launch tb3_vision vision.launch.py image_topic:=/camera/image_raw/compressed compressed:=true

입력은 바꿔 끼울 수 있다 (같은 노드, 설정만 다름)
  - Gazebo 카메라:  /camera/image_raw (sensor_msgs/Image)
  - 실물 Pi 카메라: Pi 에서 압축해 보낸 /camera/image_raw/compressed (sensor_msgs/CompressedImage)
  - 녹화 영상:      image_source 노드가 파일을 읽어 CompressedImage 로 발행

출력 /person_observation (std_msgs/String, JSON 한 줄)
  heartbeat person 필드(detected, confidence, posture, activity, observation_quality, observed_at)
  + 내부용(candidate, lying_ratio, cand_lying_ratio, lying_confirmed, face_ok, box, infer_ms ...)
  커스텀 메시지 대신 JSON 을 쓴 이유: ament_python 패키지만으로 끝내고, 필드를 늘려도 빌드가 필요 없게.

처리 방식: 영상 콜백은 '최신 한 장'만 저장하고, 타이머(max_fps)가 그 한 장을 추론한다.
추론이 느려도 밀린 영상이 쌓이지 않는다(항상 가장 최근 장면을 본다).
"""
import json
import math
import os
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, String

from tb3_vision.pose_core import PoseDetector, draw
from tb3_vision.posture import PostureTracker


def image_to_bgr(msg):
    """sensor_msgs/Image → BGR numpy (cv_bridge 없이: ROS 시스템 numpy 와 pip numpy 충돌을 피하려고)."""
    ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
    if ch is None:
        raise ValueError(f'지원 안 하는 encoding: {msg.encoding}')
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if msg.encoding == 'mono8':
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    return a.copy()


class VisionNode(Node):
    def __init__(self):
        super().__init__('tb3_vision')
        p = self.declare_parameter
        p('image_topic', '/camera/image_raw')
        p('compressed', False)
        p('model', os.path.expanduser('~/tb3_models/yolo26m-pose.pt'))
        p('imgsz', 640)
        p('device', '0')
        p('rotate', 'fallback')            # off / fallback / always
        p('max_fps', 10.0)
        p('min_conf', 0.10)
        p('cand_conf', 0.30)
        p('person_conf', 0.55)
        p('dark_thresh', 35.0)
        # 시뮬 전용 '밤': 1 보다 작으면 입력 영상을 이만큼 어둡게 + 잡음. 로봇이 조명(light_topic)을 켜면 원래 밝기.
        # Gazebo 11 월드 조명을 바꾸는 대신 쓰는 흉내 (tools/sim/night). 실물·평상시는 1.0
        p('sim_dark_gain', 1.0)
        p('light_topic', '/tb3/light')             # 영상 평균 밝기(0~255) 중앙값이 이보다 낮으면 관찰 불가 (12/13 결정 3번)
        p('kp_ok', 0.5)
        p('torso_lying_deg', 35.0)
        p('aspect_lying', 1.25)
        p('standing_max_aspect', 0.8)
        p('standing_min_thigh_deg', 60.0)
        p('bend_min_thigh_deg', 60.0)
        p('window_sec', 2.0)
        p('lying_ratio', 0.7)
        p('activity_sec', 1.5)
        p('moving_thresh', 0.05)
        p('min_diag_px', 200.0)
        p('odom_topic', '/odom')           # 카메라 회전 보정용 (움직임 판정). 비우면 보정 안 함 (웹캠·녹화 영상)
        p('camera_hfov', 0.942)            # 카메라 수평 화각 rad (Pi 카메라·시뮬 54°)
        p('stale_sec', 2.0)
        p('timezone', 'Asia/Seoul')
        p('publish_annotated', True)       # /vision/annotated/compressed (rqt_image_view 로 보기)
        p('record_path', '')               # 비우면 녹화 안 함. 예: ~/tb3_records/vision.mp4
        p('capture_topic', '/vision/capture/compressed')   # 사진 후보: 사람 확정 검출 프레임 (Step 6). 비우면 안 냄
        p('capture_max_fps', 3.0)
        p('capture_size', [640, 480])      # 명세: 640x480 JPEG 품질 80
        p('capture_quality', 80)
        g = lambda n: self.get_parameter(n).value   # noqa: E731

        self.tz = ZoneInfo(g('timezone'))
        self.kp_ok, self.cand_conf, self.person_conf = g('kp_ok'), g('cand_conf'), g('person_conf')
        self.get_logger().info(f'모델 로딩: {g("model")} (imgsz {g("imgsz")}, device {g("device")}, rotate {g("rotate")})')
        self.det = PoseDetector(model=os.path.expanduser(g('model')), imgsz=g('imgsz'), device=g('device'), rotate=g('rotate'),
                                min_conf=g('min_conf'), person_conf=g('person_conf'), cand_conf=g('cand_conf'), kp_ok=g('kp_ok'),
                                torso_lying_deg=g('torso_lying_deg'), aspect_lying=g('aspect_lying'),
                                standing_max_aspect=g('standing_max_aspect'),
                                standing_min_thigh_deg=g('standing_min_thigh_deg'),
                                bend_min_thigh_deg=g('bend_min_thigh_deg'))
        self.det.warmup()
        self.tracker = PostureTracker(window_sec=g('window_sec'), lying_ratio=g('lying_ratio'),
                                      person_conf=g('person_conf'), cand_conf=g('cand_conf'),
                                      activity_sec=g('activity_sec'), moving_thresh=g('moving_thresh'),
                                      min_diag_px=g('min_diag_px'), hfov=g('camera_hfov'),
                                      stale_sec=g('stale_sec'), dark_thresh=g('dark_thresh'))
        self.pub = self.create_publisher(String, '/person_observation', 10)
        self.pub_vis = self.create_publisher(CompressedImage, '/vision/annotated/compressed', 2) \
            if g('publish_annotated') else None
        self.record_path = os.path.expanduser(g('record_path'))
        self.pub_cap = self.create_publisher(CompressedImage, g('capture_topic'), 2) if g('capture_topic') else None
        self.cap_period = 1.0 / g('capture_max_fps')
        self.cap_size = tuple(int(v) for v in g('capture_size'))
        self.cap_quality = int(g('capture_quality'))
        self._cap_last = 0.0
        self.writer = None

        self._latest = None
        self._latest_wall = None
        self._yaw = None                   # 오도메트리 최신 방향
        self._latest_yaw = None            # 최신 영상이 들어올 때의 방향
        if g('odom_topic'):
            self.create_subscription(Odometry, g('odom_topic'), self._on_odom, 10)
        self._last_done = None
        if g('compressed'):
            self.create_subscription(CompressedImage, g('image_topic'), self._on_image, qos_profile_sensor_data)
        else:
            self.create_subscription(Image, g('image_topic'), self._on_image, qos_profile_sensor_data)
        self.sim_dark_gain = g('sim_dark_gain')
        self._light_on = False
        if self.sim_dark_gain < 1.0:
            self.create_subscription(Bool, g('light_topic'), self._on_light, 10)
            self.get_logger().warning(f'[시뮬 밤] 입력 영상 밝기 x{self.sim_dark_gain} (조명 켜지면 원래대로)')
        self._rng = np.random.default_rng(0)
        self.create_timer(1.0 / g('max_fps'), self._process)
        self.create_timer(0.5, self._publish_if_stale)
        self.n, self.ms_sum, self.t_log = 0, 0.0, time.monotonic()
        self.get_logger().info(f'입력 {g("image_topic")} ({"compressed" if g("compressed") else "raw"}), '
                               f'최대 {g("max_fps")}fps → /person_observation')

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self._yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _on_image(self, msg):
        self._latest = msg
        self._latest_wall = time.monotonic()
        self._latest_yaw = self._yaw

    def _on_light(self, msg):
        if msg.data != self._light_on:
            self.get_logger().info(f'[시뮬 밤] 로봇 조명 {"켬 → 원래 밝기" if msg.data else "끔 → 어둡게"}')
        self._light_on = msg.data

    def _sim_night(self, frame):
        if self.sim_dark_gain >= 1.0 or self._light_on:
            return frame
        d = frame.astype(np.float32) * self.sim_dark_gain + self._rng.normal(0, 3, frame.shape)
        return np.clip(d, 0, 255).astype(np.uint8)

    def _decode(self, msg):
        if isinstance(msg, CompressedImage):
            return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        return image_to_bgr(msg)

    def _process(self):
        msg, self._latest = self._latest, None
        if msg is None:
            return
        cam_yaw = self._latest_yaw
        try:
            frame = self._decode(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'영상 변환 실패: {e}', throttle_duration_sec=5.0)
            return
        frame = self._sim_night(frame)
        fr = self.det.infer(frame)
        now = time.monotonic()
        self.tracker.update(fr, now, cam_yaw=cam_yaw)
        obs = self.tracker.observation(now, observed_at=datetime.now(self.tz).isoformat(timespec='milliseconds'))
        obs.update(infer_ms=round(fr.infer_ms, 1), frame_conf=round(fr.conf, 3), frame_posture=fr.frame_posture,
                   variant=fr.variant, torso_deg=None if fr.torso_deg is None else round(fr.torso_deg, 1),
                   image_size=[fr.width, fr.height], frame_box=fr.box, frame_face_ok=bool(fr.face_ok), frame_others=len(fr.others),
                   # 영상이 찍힌 시각(ROS 시간, 시뮬은 sim time) → robot_node 가 그 시각의 로봇 위치로 사람 위치를 계산
                   image_stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.pub.publish(String(data=json.dumps(obs)))
        self._last_done = now
        if self.pub_cap is not None and fr.conf >= self.person_conf and now - self._cap_last >= self.cap_period:
            # 사진 후보: 원본(주석 없는) 프레임. 영상 시각(stamp)이 같은 관찰의 frame_box·frame_face_ok 와 짝 → robot_node
            self._cap_last = now
            img = frame if (frame.shape[1], frame.shape[0]) == self.cap_size else cv2.resize(frame, self.cap_size)
            cap = CompressedImage(format='jpeg')
            cap.header.stamp = msg.header.stamp
            cap.data = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.cap_quality])[1].tobytes()
            self.pub_cap.publish(cap)

        if self.pub_vis is not None or self.record_path:
            vis = draw(frame, fr, obs, kp_ok=self.kp_ok, cand_conf=self.cand_conf, person_conf=self.person_conf)
            if self.pub_vis is not None:
                out = CompressedImage(format='jpeg')
                out.header.stamp = self.get_clock().now().to_msg()
                out.data = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
                self.pub_vis.publish(out)
            if self.record_path:
                if self.writer is None:
                    os.makedirs(os.path.dirname(self.record_path) or '.', exist_ok=True)
                    self.writer = cv2.VideoWriter(self.record_path, cv2.VideoWriter_fourcc(*'mp4v'), 10.0,
                                                  (vis.shape[1], vis.shape[0]))
                self.writer.write(vis)

        self.n += 1
        self.ms_sum += fr.infer_ms
        if now - self.t_log >= 10.0:
            self.get_logger().info(
                f'{self.n / (now - self.t_log):.1f}fps 추론 평균 {self.ms_sum / max(self.n, 1):.0f}ms | '
                f'detected={obs["detected"]} {obs["posture"]} conf={obs["confidence"]} '
                f'lying {obs["lying_ratio"]:.0%} 후보 {obs["cand_lying_ratio"]:.0%} | {obs["observation_quality"]}')
            self.n, self.ms_sum, self.t_log = 0, 0.0, now

    def _publish_if_stale(self):
        """카메라 영상이 끊기면 처리 루프가 멈추므로, 여기서 'unavailable' 을 대신 알린다."""
        now = time.monotonic()
        if self._last_done is None or now - self._last_done > self.tracker.stale_sec:
            self.pub.publish(String(data=json.dumps(self.tracker.observation(now))))

    def destroy_node(self):
        if self.writer is not None:
            self.writer.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""녹화 영상·이미지 폴더·카메라 장치를 CompressedImage 토픽으로 발행 (하드웨어 없이 비전 노드 시험).

    ros2 run tb3_vision image_source --ros-args -p source:=/path/video.mp4 -p fps:=5.0
    ros2 run tb3_vision image_source --ros-args -p source:='/path/frames/*.jpg' -p loop:=true
    ros2 run tb3_vision image_source --ros-args -p source:=0          # /dev/video0 (WSL 은 usbipd 필요)

실물 Pi 카메라처럼 640×480 JPEG(품질 80) 약 5fps 로 맞춰 보낸다(resize·fps·quality 파라미터).
"""
import glob
import os

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class ImageSource(Node):
    def __init__(self):
        super().__init__('image_source')
        p = self.declare_parameter
        p('source', '')
        p('topic', '/camera/image_raw/compressed')
        p('fps', 5.0)
        p('width', 640)
        p('height', 480)
        p('quality', 80)
        p('loop', True)
        g = lambda n: self.get_parameter(n).value   # noqa: E731
        src = str(g('source'))
        self.size = (g('width'), g('height'))
        self.quality = g('quality')
        self.loop = g('loop')
        self.files, self.cap, self.i = None, None, 0
        if src.isdigit():
            self.cap = cv2.VideoCapture(int(src))
        elif any(c in src for c in '*?') or os.path.isdir(src):
            pattern = os.path.join(src, '*.jpg') if os.path.isdir(src) else src
            self.files = sorted(glob.glob(os.path.expanduser(pattern)))
            if not self.files:
                raise RuntimeError(f'이미지 없음: {pattern}')
        else:
            self.cap = cv2.VideoCapture(os.path.expanduser(src))
        if self.cap is not None and not self.cap.isOpened():
            raise RuntimeError(f'열 수 없음: {src}')
        self.pub = self.create_publisher(CompressedImage, g('topic'), 5)
        self.create_timer(1.0 / g('fps'), self._tick)
        self.get_logger().info(f'{src} → {g("topic")} {self.size[0]}x{self.size[1]} {g("fps")}fps')

    def _read(self):
        if self.files is not None:
            if self.i >= len(self.files):
                if not self.loop:
                    return None
                self.i = 0
            f = cv2.imread(self.files[self.i])
            self.i += 1
            return f
        ok, f = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, f = self.cap.read()
        return f if ok else None

    def _tick(self):
        f = self._read()
        if f is None:
            return
        if (f.shape[1], f.shape[0]) != self.size:
            f = cv2.resize(f, self.size)
        msg = CompressedImage(format='jpeg')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_rgb_optical_frame'
        msg.data = cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, self.quality])[1].tobytes()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImageSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

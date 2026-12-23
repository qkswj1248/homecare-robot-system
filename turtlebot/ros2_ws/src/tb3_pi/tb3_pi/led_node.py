"""/tb3/rec_led 구독 → Pi4 GPIO 녹화 표시 LED 노드.

robot_node 가 transient_local(latched) 로 발행하므로 같은 transient_local + reliable QoS 로 구독해야
노드가 늦게 떠도 현재 송출 상태를 즉시 반영할 수 있다.
"""
from __future__ import annotations

import signal

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from tb3_pi.led import LedController


class LedNode(Node):
    def __init__(self) -> None:
        super().__init__('tb3_led')
        p = self.declare_parameter
        p('rec_led_topic', '/tb3/rec_led')
        p('backend', 'gpiod')
        p('gpio_chip', 'gpiochip0')
        p('led_pin', 18)
        p('led_active_high', True)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.led = LedController(
            pin=int(g('led_pin')),
            active_high=bool(g('led_active_high')),
            backend_mode=str(g('backend')),
            chip_name=str(g('gpio_chip')),
            info_fn=self.get_logger().info,
            error_fn=self.get_logger().error,
        )
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        topic = str(g('rec_led_topic'))
        self.create_subscription(Bool, topic, self._on_rec_led, latched)
        self.get_logger().info(
            f'녹화 LED 노드 시작: topic={topic}, backend={self.led.backend_name}, '
            f'pin=BCM{self.led.pin}, active_high={self.led.active_high}'
        )

    def _on_rec_led(self, msg: Bool) -> None:
        self.led.set(bool(msg.data))

    def destroy_node(self) -> bool:
        self.led.close()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = LedNode()

    def _on_sigterm(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

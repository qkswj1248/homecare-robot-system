"""/tb3/speech 구독 → USB 스피커 WAV 재생 노드 (Pi4 bringup 옆 실행)."""
from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from tb3_pi.speech import DEFAULT_CLIPS, SpeechPlayer


class SpeechNode(Node):
    def __init__(self) -> None:
        super().__init__('tb3_speech', automatically_declare_parameters_from_overrides=True)
        for name, default in (
            ('speech_topic', '/tb3/speech'),
            ('player', 'aplay'),
            ('audio_device', ''),
            ('sounds_dir', ''),
        ):
            if not self.has_parameter(name):
                self.declare_parameter(name, default)

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        sounds_dir = str(g('sounds_dir') or '').strip()
        if not sounds_dir:
            sounds_dir = os.path.join(get_package_share_directory('tb3_pi'), 'sounds')
        else:
            sounds_dir = os.path.expanduser(sounds_dir)

        clips: dict[str, dict[str, str]] = {}
        for dotted, param in self.get_parameters_by_prefix('clips').items():
            if '.' not in dotted:
                continue
            clip_key, field = dotted.split('.', 1)
            clips.setdefault(clip_key, {})[field] = str(param.value)
        if not clips:
            clips = {k: dict(v) for k, v in DEFAULT_CLIPS.items()}

        player_mode = str(g('player') or 'aplay').strip()
        audio_device = str(g('audio_device') or '').strip()
        self.player = SpeechPlayer(
            clips=clips,
            sounds_dir=sounds_dir,
            player=player_mode,
            audio_device=audio_device,
            info_fn=self.get_logger().info,
            warn_fn=self.get_logger().warning,
        )
        topic = str(g('speech_topic'))
        self.create_subscription(String, topic, self._on_speech, 10)
        self.get_logger().info(
            f'음성 노드 시작: topic={topic}, player={self.player.player}, '
            f'device={audio_device or "default"}, clips={sorted(clips.keys())}'
        )

    def _on_speech(self, msg: String) -> None:
        self.player.play(msg.data)

    def destroy_node(self) -> bool:
        self.player.close()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = SpeechNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

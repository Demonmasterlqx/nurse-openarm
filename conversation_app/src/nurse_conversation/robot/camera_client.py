from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage

from ..ports import CameraUnavailable
from .ros import RosBridge


class CameraClient:
    def __init__(self, ros: RosBridge, topic: str) -> None:
        self.clock = ros.node.get_clock()
        self.latest: CompressedImage | None = None
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        ros.node.create_subscription(CompressedImage, topic, self.receive, qos)

    def receive(self, image: CompressedImage) -> None:
        self.latest = image

    async def capture_jpeg(self) -> bytes:
        image = self.latest
        if image is None or (self.clock.now() - Time.from_msg(image.header.stamp)).nanoseconds > 1_000_000_000:
            raise CameraUnavailable('No head camera frame within the last second')
        return bytes(image.data)

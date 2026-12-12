import time

import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image

from ..ports import CameraUnavailable, SensorFrame
from .ros import RosBridge


class CameraClient:
    def __init__(self, ros: RosBridge, topic: str, *, overview: bool = False) -> None:
        self.clock = ros.node.get_clock()
        self.frames: dict[str, SensorFrame] = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if topic:
            ros.node.create_subscription(
                CompressedImage, topic, lambda image: self._jpeg("rgb", image), qos
            )
        if overview:
            ros.node.create_subscription(Image, "/thermal/temperature", self._thermal, qos)
            ros.node.create_subscription(
                CompressedImage, "/thermal_fusion/rgb_faces/compressed",
                lambda image: self._jpeg("faces", image), qos,
            )

    def _jpeg(self, name: str, image: CompressedImage) -> None:
        if image.data:
            self.frames[name] = SensorFrame(
                bytes(image.data), Time.from_msg(image.header.stamp).nanoseconds, time.monotonic_ns()
            )

    def _thermal(self, image: Image) -> None:
        width, height = image.width, image.height
        if (
            image.encoding != "16SC1" or not width or not height
            or image.step < width * 2 or len(image.data) < height * image.step
        ):
            return
        pixels = np.ndarray(
            (height, width), dtype=">i2" if image.is_bigendian else "<i2",
            buffer=image.data, strides=(image.step, 2),
        )
        self.frames["thermal"] = SensorFrame(
            pixels.astype("<i2", copy=False).tobytes(),
            Time.from_msg(image.header.stamp).nanoseconds, time.monotonic_ns(), width, height,
        )

    def frame(self, name: str) -> tuple[SensorFrame, int] | None:
        """Read one immutable ROS callback result and its age in nanoseconds."""
        frame = self.frames.get(name)
        if frame is None:
            return None
        age = time.monotonic_ns() - frame.received_ns
        if frame.stamp_ns:
            age = max(age, self.clock.now().nanoseconds - frame.stamp_ns)
        return frame, age

    async def capture_jpeg(self) -> bytes:
        latest = self.frame("rgb")
        if latest is None or not latest[0].stamp_ns or latest[1] > 1_000_000_000:
            raise CameraUnavailable("No head camera frame within the last second")
        return latest[0].data

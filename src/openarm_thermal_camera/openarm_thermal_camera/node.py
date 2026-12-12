import math
import signal
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image

from .ti2 import HEIGHT, WIDTH, acquire


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('thermal')
    qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
    images = node.create_publisher(Image, '~/temperature', qos)
    infos = node.create_publisher(CameraInfo, '~/camera_info', qos)
    fx = WIDTH / 2 / math.tan(math.radians(56.2 / 2))
    fy = HEIGHT / 2 / math.tan(math.radians(42.2 / 2))
    cx, cy = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
    info = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model='plumb_bob', d=[0.] * 5,
                      k=[fx, 0., cx, 0., fy, cy, 0., 0., 1.], r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                      p=[fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.])
    info.header.frame_id = 'thermal_camera_optical_frame'
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    def publish(received, temperature):
        nonlocal streaming
        info.header.stamp = received.to_msg()
        images.publish(Image(header=info.header, height=HEIGHT, width=WIDTH, encoding='16SC1',
                             step=WIDTH * 2, data=temperature.tobytes()))
        infos.publish(info)
        if not streaming:
            node.get_logger().info(f'ATK-TI2 streaming {WIDTH}x{HEIGHT}')
            streaming = True

    try:
        while not stop.is_set():
            streaming = False
            try:
                acquire(stop, node.get_clock().now, publish)
            except (OSError, ValueError) as exc:
                node.get_logger().error(str(exc), throttle_duration_sec=5)
                stop.wait(1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

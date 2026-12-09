"""Feed a running fusion node at the camera rates and sample its process CPU."""
import argparse
import io
import time
from zipfile import ZipFile

import numpy as np
import psutil
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from openarm_perception_msgs.msg import FaceTemperatureArray
from openarm_thermal_fusion.alignment import RGB_K


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pid', type=int)
    parser.add_argument('pairs', nargs='+')
    args = parser.parse_args()
    process = psutil.Process(args.pid)
    rclpy.init()
    node = rclpy.create_node('fusion_replay_observer')
    rgb = node.create_publisher(CompressedImage, '/head_camera/color/image_raw/compressed', qos)
    info = node.create_publisher(CameraInfo, '/head_camera/color/camera_info', qos)
    thermal = node.create_publisher(Image, '/thermal/temperature', qos)
    camera = CameraInfo(k=RGB_K.ravel())
    ages, counts = [], []

    def receive(msg):
        ages.append((node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e6)
        counts.append(len(msg.faces))

    def send_rgb():
        jpeg.header.stamp = camera.header.stamp = node.get_clock().now().to_msg()
        info.publish(camera)
        rgb.publish(jpeg)

    def send_thermal():
        image.header.stamp = node.get_clock().now().to_msg()
        thermal.publish(image)

    def spin(seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=remaining)

    node.create_subscription(FaceTemperatureArray, '/thermal_fusion/faces', receive, qos)
    node.create_timer(1 / 15, send_rgb)
    node.create_timer(1 / 25, send_thermal)
    for pair in args.pairs:
        with ZipFile(pair) as archive:
            jpeg = CompressedImage(format='jpeg', data=archive.read('rgb.jpg'))
            raw = np.load(io.BytesIO(archive.read('temperature.npy')))
            image = Image(height=192, width=256, step=512, encoding='16SC1', data=raw.tobytes())
        spin(6)
        ages.clear()
        counts.clear()
        process.cpu_percent()
        start = time.monotonic()
        spin(30)
        print(pair, len(ages), 'Hz', len(ages) / (time.monotonic() - start), 'CPU%', process.cpu_percent(),
              'faces', set(counts), 'RGB to faces p50/p95 ms', np.percentile(ages, [50, 95]), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

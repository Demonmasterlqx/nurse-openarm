"""Loop one camera-pair.zip as ROS sensor inputs for manual replay."""
import argparse
import io
import json
from pathlib import Path
from zipfile import ZipFile

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from openarm_thermal_fusion.alignment import RGB_K, THERMAL_SIZE


def load_pair(path):
    with ZipFile(path) as archive:
        meta = json.loads(archive.read('pair.json'))
        jpeg = archive.read('rgb.jpg')
        raw = np.load(io.BytesIO(archive.read('temperature.npy')), allow_pickle=False)

    skew_ns = meta['rgb']['received_ns'] - meta['thermal']['received_ns']
    if abs(skew_ns) >= 100_000_000:
        raise ValueError('融合要求 RGB 与 TI2 的时间差小于 100 ms')
    scale = meta['thermal']['temperature_scale_celsius']
    if raw.shape != THERMAL_SIZE[::-1] or raw.dtype != np.int16 or scale != 0.1:
        raise ValueError('TI2 温度矩阵应为 192×256 int16，单位 0.1 °C')

    color = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if color is None:
        raise ValueError('彩色图解码失败')
    height, width = color.shape[:2]
    k = np.diag([width / 1280, height / 720, 1]) @ RGB_K
    info = CameraInfo(width=width, height=height, distortion_model='plumb_bob', d=[0.] * 5,
                      k=k.ravel(), r=np.eye(3).ravel(), p=np.column_stack((k, np.zeros(3))).ravel())
    info.header.frame_id = 'head_camera_color_optical_frame'
    rgb = CompressedImage(header=info.header, format='jpeg', data=jpeg)
    thermal = Image(height=raw.shape[0], width=raw.shape[1], encoding='16SC1',
                    step=raw.shape[1] * raw.itemsize, data=raw.tobytes())
    thermal.header.frame_id = 'thermal_camera_optical_frame'
    return info, rgb, thermal, skew_ns


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sample = Path(__file__).with_name('data') / 'camera-pair.zip'
    parser.add_argument('pair', type=Path, nargs='?', default=sample)
    args = parser.parse_args(remove_ros_args()[1:])
    info, rgb, thermal, skew_ns = load_pair(args.pair)
    # Anchor the newer capture at now so neither sample is dated in the future.
    rgb_age = Duration(nanoseconds=max(-skew_ns, 0))
    thermal_age = Duration(nanoseconds=max(skew_ns, 0))

    rclpy.init()
    node = rclpy.create_node('camera_pair_replay')
    qos = qos_profile_sensor_data
    infos = node.create_publisher(CameraInfo, '/head_camera/color/camera_info', qos)
    images = node.create_publisher(CompressedImage, '/head_camera/color/image_raw/compressed', qos)
    temperatures = node.create_publisher(Image, '/thermal/temperature', qos)

    def publish():
        now = node.get_clock().now()
        info.header.stamp = (now - rgb_age).to_msg()
        thermal.header.stamp = (now - thermal_age).to_msg()
        infos.publish(info)
        images.publish(rgb)
        temperatures.publish(thermal)

    node.create_timer(1 / 3, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

from dataclasses import asdict
import math
from pathlib import Path
from tempfile import NamedTemporaryFile

from ament_index_python.packages import get_package_share_path
import cv2
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
import yaml

from openarm_perception_msgs.msg import FaceTemperature, FaceTemperatureArray
from .alignment import Calibration, analyze, draw_faces
from .head_segmentation import HeadSegmenter
from .replay import prepare


def paired(rgb, thermal, callback):
    sync = ApproximateTimeSynchronizer([rgb, thermal], queue_size=10, slop=0.1)
    sync.registerCallback(callback)
    return sync


def encode_jpeg(header, image):
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 86])
    if not ok:
        raise ValueError('叠加图编码失败')
    return CompressedImage(header=header, format='jpeg', data=jpeg.tobytes())


def settings(values):
    config = Calibration.parse({key: values[key] for key in Calibration.__dataclass_fields__})
    if not 0 <= values['alpha'] <= 1:
        raise ValueError('叠加透明度须在 0 至 1 之间')
    if not math.isfinite(values['rate_hz']) or values['rate_hz'] <= 0:
        raise ValueError('rate_hz 须为正有限数值')
    return config


class Fusion(Node):
    def __init__(self):
        super().__init__('thermal_fusion')
        read_only = ParameterDescriptor(read_only=True)
        default = get_package_share_path('openarm_thermal_fusion') / 'config/thermal_calibration.yaml'
        self.path = Path(self.declare_parameter('calibration_file', str(default), read_only).value).resolve()
        defaults = asdict(Calibration.parse(yaml.safe_load(self.path.read_text())))
        defaults.update(alpha=0.45, freeze=False, rate_hz=3.0)
        self.values = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        self.calibration = settings(self.values)
        device = self.declare_parameter('device', 'GPU', read_only).value
        self.detector = HeadSegmenter(device)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.images = self.create_publisher(CompressedImage, '~/image/compressed', qos)
        self.rgb_faces = self.create_publisher(CompressedImage, '~/rgb_faces/compressed', qos)
        self.faces = self.create_publisher(FaceTemperatureArray, '~/faces', qos)
        self.create_subscription(CameraInfo, '/head_camera/color/camera_info', self.camera_info, qos)
        self.sync = paired(Subscriber(self, CompressedImage, '/head_camera/color/image_raw/compressed', qos),
                           Subscriber(self, Image, '/thermal/temperature', qos), self.receive)
        self.rgb_k = self.pending = self.sample = None
        self.dirty = False
        self.bridge = CvBridge()
        self.timer = self.create_timer(1 / self.values['rate_hz'], self.render)
        self.add_on_set_parameters_callback(self.validate)
        self.add_post_set_parameters_callback(self.changed)
        self.create_service(Trigger, '~/save_calibration', self.save)
        self.get_logger().info(f"Fusion ready device={device} rate_hz={self.values['rate_hz']:g} "
                               f"freeze={self.values['freeze']} calibration={self.path}")

    def camera_info(self, info):
        self.rgb_k = np.asarray(info.k).reshape(3, 3)

    def receive(self, rgb, thermal):
        self.pending = rgb, thermal

    def validate(self, params):
        try:
            settings(self.values | {param.name: param.value for param in params})
        except ValueError as exc:
            self.get_logger().warning(f'Parameters rejected: {exc}')
            return SetParametersResult(reason=str(exc))
        return SetParametersResult(successful=True)

    def changed(self, params):
        previous = self.values['freeze'], self.values['rate_hz']
        self.values.update((param.name, param.value) for param in params if param.name in self.values)
        self.calibration = Calibration(**{key: self.values[key] for key in asdict(self.calibration)})
        if any(param.name == 'rate_hz' for param in params):
            self.timer.timer_period_ns = round(1e9 / self.values['rate_hz'])
        if previous != (self.values['freeze'], self.values['rate_hz']):
            self.get_logger().info(f"Fusion freeze={self.values['freeze']} rate_hz={self.values['rate_hz']:g}")
        self.dirty = True

    def save(self, _, response):
        with NamedTemporaryFile('w', dir=self.path.parent, delete=False) as out:
            tmp = Path(out.name)
            yaml.safe_dump(asdict(self.calibration), out, sort_keys=False)
        try:
            tmp.replace(self.path)
        finally:
            tmp.unlink(missing_ok=True)
        response.success, response.message = True, str(self.path)
        self.get_logger().info(f'Calibration saved: {self.path}')
        return response

    def render(self):
        if self.pending and self.rgb_k is not None and (not self.values['freeze'] or self.sample is None):
            rgb, thermal = self.pending
            self.pending = None
            raw = self.bridge.imgmsg_to_cv2(thermal)
            data = prepare(self.detector, rgb.data, raw)
            skew = (Time.from_msg(rgb.header.stamp) - Time.from_msg(thermal.header.stamp)).nanoseconds / 1e6
            if self.sample is None:
                self.get_logger().info('First synchronized RGB/TI2 pair')
            self.sample = data, rgb, skew, self.rgb_k
        elif self.sample is None or not self.dirty:
            return
        self.dirty = False
        (color, raw, heads), rgb, skew, rgb_k = self.sample
        overlay, records = analyze(color, raw, heads, self.calibration, self.values['alpha'], rgb_k)
        self.images.publish(encode_jpeg(rgb.header, overlay))
        if self.rgb_faces.get_subscription_count():
            if records:
                annotated = color.copy()
                draw_faces(annotated, records, large_labels=True)
                self.rgb_faces.publish(encode_jpeg(rgb.header, annotated))
            else:
                self.rgb_faces.publish(rgb)
        faces = []
        for record in records:
            for key in ('face_max_c', 'estimated_oral_c'):
                if record[key] is None:
                    record[key] = math.nan
            faces.append(FaceTemperature(**record))
        self.faces.publish(FaceTemperatureArray(header=rgb.header, rgb_minus_thermal_ms=skew, faces=faces))


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = Fusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

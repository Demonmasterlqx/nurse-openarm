"""Observe a warmed-up fake controller and its head sensors for five minutes."""
import argparse
from collections import Counter
from pathlib import Path
import re
import time

from diagnostic_msgs.msg import DiagnosticArray
import numpy as np
import psutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo

from openarm_perception_msgs.msg import FaceTemperatureArray


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manager_log', type=Path)
    parser.add_argument('--fusion-pid', type=int)
    args = parser.parse_args()
    manager = args.manager_log.read_text()
    assert manager.count("from plugin 'mock_components/GenericSystem'") == 2
    counts, diagnostics, ages = Counter(), [], []
    rclpy.init()
    node = rclpy.create_node('fusion_control_observer')

    def diag(msg):
        for status in msg.status:
            if status.name == 'controller_manager: Controller Manager Activity':
                diagnostics.append({v.key: v.value for v in status.values})

    def faces(msg):
        counts['faces'] += len(msg.faces)
        ages.append((node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e6)

    node.create_subscription(DiagnosticArray, '/diagnostics', diag, 5)
    node.create_subscription(FaceTemperatureArray, '/thermal_fusion/faces', faces, qos_profile_sensor_data)
    for topic in ('/head_camera/color/camera_info', '/thermal/camera_info'):
        node.create_subscription(CameraInfo, topic, lambda _, name=topic: counts.update([name]), qos_profile_sensor_data)
    fusion = psutil.Process(args.fusion_pid) if args.fusion_pid else None
    if fusion:
        fusion.cpu_percent()
    offset = args.manager_log.stat().st_size
    start = time.monotonic()
    while time.monotonic() - start < 302:
        rclpy.spin_once(node, timeout_sec=0.2)
    elapsed = time.monotonic() - start
    log = args.manager_log.read_bytes()[offset:].decode()
    print('seconds', elapsed, 'manager log lines', len(log.splitlines()), 'overrun/timeout',
          [len(re.findall(pattern, log, re.I)) for pattern in ('Overrun detected', 'timeout')])
    print('messages', dict(counts), 'diagnostics', len(diagnostics), 'first/last', diagnostics[0], diagnostics[-1])
    if fusion:
        print('CPU%', fusion.cpu_percent(), 'fused', len(ages), 'RGB to faces p50/p95 ms', np.percentile(ages, [50, 95]))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

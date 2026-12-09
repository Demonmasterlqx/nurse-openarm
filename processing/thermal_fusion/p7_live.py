from contextlib import contextmanager
import json
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import psutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from openarm_perception_msgs.msg import FaceTemperatureArray


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
WINDOW = 20


@contextmanager
def running(args, log):
    with (HERE / log).open('w') as out:
        process = subprocess.Popen(args, cwd=HERE, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=20)


def metrics(node, fusion):
    skew, latency, counts = [], [], []

    def faces(msg):
        stamp = Time.from_msg(msg.header.stamp)
        latency.append((node.get_clock().now() - stamp).nanoseconds / 1e6)
        skew.append(msg.rgb_minus_thermal_ms)
        counts.append(len(msg.faces))

    node.create_subscription(FaceTemperatureArray, '/thermal_fusion/faces', faces, qos_profile_sensor_data)
    process = next(child for child in psutil.Process(fusion.pid).children(recursive=True)
                   if any(arg.endswith('/lib/openarm_thermal_fusion/thermal_fusion') for arg in child.cmdline()))
    process.cpu_percent()
    start = time.monotonic()
    while time.monotonic() - start < WINDOW:
        rclpy.spin_once(node, timeout_sec=0.4)
    print(json.dumps({'samples': len(skew), 'hz': len(skew) / (time.monotonic() - start),
                      'cpu_percent': process.cpu_percent(), 'faces_seen': sum(counts),
                      'skew_min_p50_p95_max_ms': np.percentile(skew, [0, 50, 95, 100]).tolist(),
                      'rgb_to_faces_min_p50_p95_max_ms': np.percentile(latency, [0, 50, 95, 100]).tolist()}), flush=True)


def hz(label, topic):
    return running(['ros2', 'topic', 'hz', topic, '--window', '150'], f'p7-hz-{label}.log')


def main():
    sensors = ['ros2', 'launch', 'openarm_thermal_fusion', 'head_sensors.launch.py', 'fps:=15']
    manager = HERE / 'p7-fake.log'
    with running(['ros2', 'launch', 'openarm_mit_bringup', 'openarm_mit.bimanual.launch.py',
                  'use_fake_hardware:=true', 'vr_ik:=false', 'rviz:=false'], manager.name):
        with running([*sensors, 'fusion:=false'], 'p7-sensors-off.log'):
            time.sleep(8)
            hardware = subprocess.check_output(['ros2', 'control', 'list_hardware_components'], text=True, timeout=15)
            assert 'mock_components/GenericSystem' in hardware and 'openarm_hardware/OpenArmHW' not in hardware, hardware
            print(hardware, flush=True)
            start = manager.stat().st_size
            time.sleep(WINDOW)
            (HERE / 'p7-control-off.log').write_bytes(manager.read_bytes()[start:])
        with running(sensors, 'p7-sensors-on.log') as fusion:
            time.sleep(9)
            rclpy.init()
            node = rclpy.create_node('thermal_test_observer')
            start = manager.stat().st_size
            try:
                metrics(node, fusion)
            finally:
                node.destroy_node()
                rclpy.shutdown()
            (HERE / 'p7-control-on.log').write_bytes(manager.read_bytes()[start:])
            with hz('rgb', '/head_camera/color/image_raw/compressed'), hz('thermal', '/thermal/temperature'), \
                    hz('overlay', '/thermal_fusion/image/compressed'):
                time.sleep(10)
            with running([str(ROOT / 'vr_teleop/scripts/run.sh'), 'camera_preview', '--stop-after', '40s'], 'p7-preview.log'):
                time.sleep(4)
                with running([ROOT / 'vr_teleop/.venv/bin/python', HERE / 'p7_peer.py'], 'p7-webrtc.log') as peer:
                    subprocess.run([ROOT / 'conversation_app/.venv/bin/python', HERE / 'p7_capture.py'], check=True, timeout=15)
                    assert peer.wait(timeout=35) == 0


if __name__ == '__main__':
    main()

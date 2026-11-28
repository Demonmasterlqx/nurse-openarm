# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

import signal
import subprocess
import time
from pathlib import Path

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from openarm_vr_ik.mapping import JOINTS, SIDES
from openarm_vr_ik.qos import LATCHED, LATEST


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM])
def test_ik_process_exits_zero_during_joint_feedback(signum):
    rclpy.init()
    node = rclpy.create_node("vr_shutdown_test")
    pub = node.create_publisher(JointState, "/joint_states", LATEST)
    msg = JointState(name=sum((JOINTS[s] for s in SIDES), []), position=[0.0] * 16)
    active = []
    node.create_subscription(Bool, "/vr/active", active.append, LATCHED)
    executable = Path(get_package_prefix("openarm_vr_ik")) / "lib/openarm_vr_ik/ik_node"
    proc = subprocess.Popen(
        [executable], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
    )
    try:
        deadline = time.monotonic() + 15
        while not active and time.monotonic() < deadline and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.02)
        assert active and pub.get_subscription_count() == 1
        for i in range(100):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            if i == 50:
                proc.send_signal(signum)
            time.sleep(0.001)
        output, _ = proc.communicate(timeout=5)
        assert proc.returncode == 0, output
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()

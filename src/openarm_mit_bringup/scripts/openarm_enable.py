#!/usr/bin/python3
"""Request motor power on both arms and wait for physical drive feedback."""

import argparse
import time
from uuid import uuid4

import rclpy
from openarm_control_msgs.msg import DriveState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


SIDES = ('left', 'right')
LABELS = {DriveState.ENABLED: 'enabled', DriveState.DISABLED: 'disabled',
          DriveState.ENABLING: 'enabling', DriveState.UNCONFIRMED: 'unconfirmed',
          DriveState.REJECTED: 'rejected'}


def set_enabled(node, enable):
    topic = '/openarm/enable'
    pub = node.create_publisher(Bool, topic, 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    states = {}
    writer = None

    def receive(side):
        def update(msg):
            if bytes(msg.request_writer) == writer and msg.requested_enable == enable:
                states[side] = msg
            else:
                states.pop(side, None)
        return update

    for side in SIDES:
        node.create_subscription(DriveState, f'/openarm/{side}/drive_state', receive(side), qos)
    target = DriveState.ENABLED if enable else DriveState.DISABLED
    matched = 0
    single_side_at = time.monotonic() + 1.0
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        if writer is None:
            for endpoint in node.get_publishers_info_by_topic(topic):
                if endpoint.node_name == node.get_name() and endpoint.node_namespace == node.get_namespace():
                    writer = bytes(endpoint.endpoint_gid)
                    break
        count = min(len(SIDES), pub.get_subscription_count())
        # Deliver a stop to the first available arm immediately. Also reach a second
        # arm if DDS matches it later, without periodically replaying a command.
        if count > matched and (not enable or count >= len(SIDES) or time.monotonic() >= single_side_at):
            pub.publish(Bool(data=enable))
            matched = count
            deadline = max(deadline, time.monotonic() + 3.0)
        if len(states) == len(SIDES) and all(s.state in (target, DriveState.REJECTED) for s in states.values()):
            break
        rclpy.spin_once(node, timeout_sec=0.03)

    for side in SIDES:
        msg = states.get(side)
        detail = LABELS[msg.state] if msg else 'no acknowledgement'
        if msg and msg.unconfirmed_joints:
            detail += ' (' + ', '.join(msg.unconfirmed_joints) + ')'
        print(f'{side}: {detail}')
    return len(states) == len(SIDES) and all(s.state == target for s in states.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('disable', 'enable'))
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('openarm_enable_' + uuid4().hex)
    try:
        return 0 if set_enabled(node, args.command == 'enable') else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

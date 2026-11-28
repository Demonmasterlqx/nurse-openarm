#!/usr/bin/python3
# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
"""ros2 launch prefix for the gateway in the scripted acceptance test."""

import runpy
import sys
from unittest.mock import patch

from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.service_introspection import ServiceIntrospectionState


if __name__ == "__main__":
    create_client = Node.create_client

    def observed_client(node, srv_type, *args, **kwargs):
        client = create_client(node, srv_type, *args, **kwargs)
        if srv_type is CancelGoal:
            client.configure_introspection(
                node.get_clock(),
                QoSProfile(depth=10),
                ServiceIntrospectionState.CONTENTS,
            )
        return client

    sys.argv.pop(0)
    with patch.object(Node, "create_client", observed_client):
        runpy.run_path(sys.argv[0], run_name="__main__")

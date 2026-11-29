#!/usr/bin/python3
"""Switch each side's motion controllers when its motor power state changes."""

from itertools import cycle

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from openarm_control_msgs.msg import DriveState
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class DriveControllers(Node):
    def __init__(self):
        super().__init__('openarm_drive_controllers')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.desired = {}
        self.applied = {}
        self.listing = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.switch = self.create_client(SwitchController, '/controller_manager/switch_controller')
        self.pending = None
        self.sides = cycle(('left', 'right'))
        for side in ('left', 'right'):
            self.create_subscription(DriveState, f'/openarm/{side}/drive_state', self.callback(side), qos)
        self.create_timer(0.05, self.reconcile)

    def callback(self, side):
        def state(msg):
            if msg.state != DriveState.ENABLING:
                self.desired[side] = msg.state == DriveState.ENABLED
        return state

    def reconcile(self):
        if self.pending or not self.switch.service_is_ready() or not self.listing.service_is_ready():
            return
        # Each arm gets its own switch result. Leave a deliberate JTC/direct switch alone.
        side = next(self.sides)
        if self.desired.get(side) != self.applied.get(side):
            self.pending = self.listing.call_async(ListControllers.Request())
            self.pending.add_done_callback(lambda f: self.switch_controllers(side, f.result()))

    def switch_controllers(self, side, listing):
        self.pending = None
        enabled = self.desired[side]
        states = {c.name: c.state for c in listing.controller}
        names = [f'{side}_{kind}_controller' for kind in ('mit', 'joint_trajectory', 'gripper')]
        if any(states.get(n) not in ('active', 'inactive') for n in names):
            return
        start = [n for n in names if enabled and states[n] == 'inactive']
        stop = [n for n in reversed(names) if not enabled and states[n] == 'active']
        if not start and not stop:
            self.applied[side] = enabled
            return
        request = SwitchController.Request(activate_controllers=start, deactivate_controllers=stop,
                                          strictness=SwitchController.Request.STRICT,
                                          timeout=Duration(seconds=2).to_msg())
        self.pending = self.switch.call_async(request)

        def finished(future):
            self.pending = None
            reply = future.result()
            if reply.ok:
                self.applied[side] = enabled
            else:
                self.get_logger().warning(f'{side} controller switch: {reply.message}', throttle_duration_sec=2.0)

        self.pending.add_done_callback(finished)


def main():
    rclpy.init()
    node = DriveControllers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

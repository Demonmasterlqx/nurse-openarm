"""Control ownership arbiter for both arms and grippers.

Node `command_gateway`.

  /openarm/control/acquire  openarm_control_msgs/srv/AcquireControl
  /openarm/control/release  openarm_control_msgs/srv/ReleaseControl
  /openarm/control/owner    openarm_control_msgs/msg/ControlOwner
                            (depth 1, transient local; on change and at 2 Hz)

One owner at a time, held by a lease. Acquire is granted when nobody holds
the arms, the holder's lease has expired, or the caller already holds it.
There is no preemption. Expiry is checked on every request and by the 2 Hz
timer, which publishes the change.

V1 is cooperative: the gateway does not intercept commands. Participants:
  care_motion   care_motion_server acquires before each motion
  vr            openarm_vr_ik acquires when it engages and stays idle when refused
  moveit        not integrated yet (documented gap)
"""

import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from openarm_control_msgs.msg import ControlOwner
from openarm_control_msgs.srv import AcquireControl, ReleaseControl


class Gateway(Node):
    def __init__(self):
        super().__init__("command_gateway")
        self.owner = ""
        self.deadline = 0.0
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(ControlOwner, "/openarm/control/owner", qos)
        self.create_service(AcquireControl, "/openarm/control/acquire", self.acquire)
        self.create_service(ReleaseControl, "/openarm/control/release", self.release)
        self.create_timer(0.5, self.publish)
        self.publish()

    def expire(self):
        if self.owner and time.monotonic() >= self.deadline:
            self.owner = ""

    def publish(self):
        self.expire()
        now = self.get_clock().now()
        msg = ControlOwner(owner=self.owner)
        msg.header.stamp = now.to_msg()
        if self.owner:
            msg.lease_until = (now + Duration(seconds=self.deadline - time.monotonic())).to_msg()
        self.publisher.publish(msg)

    def acquire(self, request, response):
        self.expire()
        response.granted = (
            request.owner in ("care_motion", "vr", "moveit")
            and 0 < request.lease_s <= 5
            and self.owner in ("", request.owner)
        )
        if response.granted:
            self.owner = request.owner
            self.deadline = time.monotonic() + request.lease_s
        self.publish()
        response.current_owner = self.owner
        return response

    def release(self, request, response):
        self.expire()
        response.released = bool(self.owner) and self.owner == request.owner
        if response.released:
            self.owner = ""
        self.publish()
        return response


def main() -> None:
    rclpy.init()
    node = Gateway()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

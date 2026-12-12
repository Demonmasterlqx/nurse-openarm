"""ROS 2 service node for the Arduino face."""

import rclpy
from rclpy.node import Node

from openarm_control_msgs.srv import SetFaceExpression

from .driver import FaceDriver


SERVICE_NAME = "/openarm/face/set_expression"


class FaceNode(Node):
    def __init__(self) -> None:
        super().__init__("openarm_face")
        serial_port = self.declare_parameter(
            "serial_port", "/dev/ttyOpnenArmFacePort"
        ).value
        use_fake_hardware = self.declare_parameter("use_fake_hardware", False).value
        startup_delay = self.declare_parameter("startup_delay", 2.0).value
        self.driver = FaceDriver(
            str(serial_port), float(startup_delay), bool(use_fake_hardware)
        )
        self.service = self.create_service(SetFaceExpression, SERVICE_NAME, self.set_expression)
        self.get_logger().info(
            f"face service ready at {SERVICE_NAME} (fake={bool(use_fake_hardware)})"
        )

    def set_expression(self, request, response):
        result = self.driver.set_expression(request.expression)
        response.success = result.success
        response.status = result.status
        response.message = result.message
        return response

    def destroy_node(self):
        self.driver.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

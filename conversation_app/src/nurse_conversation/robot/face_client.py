"""ROS service client for the OpenArm face."""

import asyncio

from rclpy.exceptions import InvalidHandle
from rclpy.impl.implementation_singleton import rclpy_implementation
from openarm_control_msgs.srv import SetFaceExpression

from .ros import RosBridge

FACE_SERVICE = "/openarm/face/set_expression"
SERVICE_TIMEOUT = 5.0


class FaceClient:
    def __init__(self, ros: RosBridge) -> None:
        self.ros = ros
        self.client = ros.node.create_client(SetFaceExpression, FACE_SERVICE)

    async def set_expression(self, expression: str) -> dict:
        if not self.client.service_is_ready():
            return {
                "success": False,
                "status": "unavailable",
                "message": f"face service unavailable: {FACE_SERVICE}",
                "expression": expression,
            }
        request = SetFaceExpression.Request(expression=expression)
        try:
            future = self.ros.future(self.client.call_async(request))
            response = await asyncio.wait_for(future, SERVICE_TIMEOUT)
        except (
            asyncio.TimeoutError,
            rclpy_implementation.RCLError,
            InvalidHandle,
            OSError,
            RuntimeError,
        ) as exc:
            return {
                "success": False,
                "status": "unconfirmed" if isinstance(exc, asyncio.TimeoutError) else "unavailable",
                "message": f"face service call failed: {exc}",
                "expression": expression,
            }
        return {
            "success": response.success,
            "status": response.status,
            "message": response.message,
            "expression": expression,
        }

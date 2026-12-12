"""ROS service client for the OpenArm face."""

import asyncio

from openarm_control_msgs.srv import SetFaceExpression

from .ros import RosBridge

FACE_SERVICE = "/openarm/face/set_expression"
SERVICE_TIMEOUT = 5.0
SERVICE_DISCOVERY_POLL = 0.05


class FaceClient:
    def __init__(self, ros: RosBridge) -> None:
        self.ros = ros
        self.client = ros.node.create_client(SetFaceExpression, FACE_SERVICE)

    async def set_expression(self, expression: str) -> dict:
        if not await self._wait_for_service():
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

    async def _wait_for_service(self) -> bool:
        loop = asyncio.get_running_loop()
        deadline = loop.time() + SERVICE_TIMEOUT
        while not self.client.service_is_ready():
            remaining = deadline - loop.time()
            if remaining <= 0:
                return False
            await asyncio.sleep(min(SERVICE_DISCOVERY_POLL, remaining))
        return True

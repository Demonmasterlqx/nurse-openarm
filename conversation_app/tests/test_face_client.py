import asyncio
import sys
from pathlib import Path

import pytest


pytest.importorskip("rclpy")
SetFaceExpression = pytest.importorskip("openarm_control_msgs.srv").SetFaceExpression
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from nurse_conversation.robot.face_client import FaceClient


class DelayedService:
    def __init__(self):
        self.ready_checks = 0
        self.requests = []

    def service_is_ready(self):
        self.ready_checks += 1
        return self.ready_checks >= 3

    def call_async(self, request):
        self.requests.append(request)
        response = SetFaceExpression.Response()
        response.success = True
        response.status = "submitted"
        response.message = "submitted once"
        future = asyncio.get_running_loop().create_future()
        future.set_result(response)
        return future


class FakeNode:
    def __init__(self, service):
        self.service = service

    def create_client(self, service_type, name):
        assert service_type is SetFaceExpression
        assert name == "/openarm/face/set_expression"
        return self.service


class FakeRos:
    def __init__(self, service):
        self.node = FakeNode(service)

    @staticmethod
    def future(future):
        return future


def test_delayed_discovery_sends_one_request_without_caller_sleep():
    async def run():
        service = DelayedService()
        result = await FaceClient(FakeRos(service)).set_expression("smile")
        return service, result

    service, result = asyncio.run(run())
    assert result == {
        "success": True,
        "status": "submitted",
        "message": "submitted once",
        "expression": "smile",
    }
    assert len(service.requests) == 1
    assert service.requests[0].expression == "smile"

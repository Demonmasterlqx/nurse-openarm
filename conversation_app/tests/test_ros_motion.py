"""Exercise the Jazzy action protocol on a test-only name. No hardware nodes."""

import asyncio
from threading import Event, Thread
from uuid import uuid4
from unittest.mock import AsyncMock

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from openarm_control_msgs.action import ExecuteCareMotion as Action
from rclpy.context import Context

from nurse_conversation.config import load_config
from nurse_conversation.main import run

from nurse_conversation.event_bus import EventBus
from nurse_conversation.ports import MotionGoal, MotionResult, MotionUnconfirmed
from nurse_conversation.profile import load_profile
from nurse_conversation.robot import motion_client
from nurse_conversation.robot.ros import RosBridge
from nurse_conversation.task_manager import TaskManager


class Stub:
    def __init__(self, node, name, action_type):
        self.action_type = action_type
        self.early_error = None
        self.goal_received, self.allow_ack = Event(), Event()
        self.executing, self.allow_feedback = Event(), Event()
        self.cancel_received, self.finish = Event(), Event()
        self.cancels = 0
        self.goals = []
        self.cancel_response = CancelResponse.ACCEPT
        self.server = ActionServer(
            node,
            action_type,
            name,
            self.execute,
            result_timeout=1,
            callback_group=ReentrantCallbackGroup(),
            goal_callback=self.goal,
            cancel_callback=self.cancel,
        )

    def goal(self, request):
        self.goals.append(request)
        self.goal_received.set()
        self.allow_ack.wait(5)
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        self.cancels += 1
        self.cancel_received.set()
        return self.cancel_response

    def execute(self, handle):
        self.handle = handle
        self.executing.set()
        if self.early_error is not None:
            handle.abort()
            return self.action_type.Result(error_code=self.early_error, message="rejected")
        self.allow_feedback.wait()
        handle.publish_feedback(self.action_type.Feedback(phase="executing", progress=0.1))
        self.finish.wait()
        if handle.is_cancel_requested:
            handle.canceled()
            return self.action_type.Result(
                error_code=self.action_type.Result.CANCELED, message="stopped"
            )
        handle.succeed()
        return self.action_type.Result(success=True)


@pytest.fixture
async def ros_action(request):
    name = f"/conversation_review_{uuid4().hex}/motion"
    action_type, _, field, errors = getattr(request, "param", motion_client.CARE_ACTION)
    bridge = RosBridge(asyncio.get_running_loop())
    node = rclpy.create_node("conversation_test_server")
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    stub = Stub(node, name, action_type)
    thread = Thread(target=executor.spin)
    thread.start()
    try:
        yield motion_client.MotionClient(bridge, action_type, name, field, errors), stub
    finally:
        stub.allow_ack.set()
        stub.allow_feedback.set()
        stub.finish.set()
        if stub.goal_received.is_set():
            await until(stub.executing.is_set)
            await until(lambda: not stub.handle.is_active)
        executor.shutdown()
        thread.join()
        stub.server.destroy()
        node.destroy_node()
        bridge.shutdown()


async def until(predicate, timeout=4):
    async with asyncio.timeout(timeout):
        while not predicate():
            await asyncio.sleep(0.01)


@pytest.mark.parametrize("before_ack", [True, False])
async def test_stop_before_first_feedback(ros_action, before_ack):
    client, stub = ros_action
    tasks = TaskManager({"salute": client}, EventBus(), 0.8, AsyncMock())
    if not before_ack:
        stub.allow_ack.set()
    start = asyncio.create_task(tasks.start_motion("salute", "left"))
    await until(stub.goal_received.is_set if before_ack else stub.executing.is_set)
    stop = asyncio.create_task(tasks.cancel_current(True))
    await asyncio.sleep(0.02)
    assert not stop.done()
    stub.allow_ack.set()
    await until(stub.cancel_received.is_set)
    assert not stop.done()
    await until(lambda: stub.handle.is_cancel_requested)
    stub.allow_feedback.set()
    stub.finish.set()
    result = await asyncio.wait_for(stop, 3)
    assert result == {"status": "canceled", "task_id": stub.goals[0].request_id}
    assert stub.cancels == len(stub.goals) == 1
    await start
    assert tasks.status()["status"] == "canceled"
    await tasks.close()


async def test_rejected_cancel_can_be_retried(ros_action):
    client, stub = ros_action
    tasks = TaskManager({"wave": client}, EventBus(), 0.8, AsyncMock())
    stub.allow_ack.set()
    stub.allow_feedback.set()
    await tasks.start_motion("wave", "")
    stub.cancel_response = CancelResponse.REJECT
    assert (await tasks.cancel_current(True))["status"] == "cancel_rejected"
    assert tasks.status()["status"] == "running"
    stub.cancel_response = CancelResponse.ACCEPT
    stop = asyncio.create_task(tasks.cancel_current(True))
    await until(lambda: stub.cancels == 2)
    # CancelResponse.ACCEPT precedes the goal transition into CANCELING in rclpy.
    await until(lambda: stub.handle.is_cancel_requested)
    stub.finish.set()
    assert (await stop)["status"] == "canceled"
    await tasks.close()


async def test_first_feedback_after_twelve_seconds(ros_action):
    client, stub = ros_action
    stub.allow_ack.set()
    feedback = []
    handle = await client.submit(MotionGoal("wave", "", 0.8, "slow-plan"), feedback.append)
    release = asyncio.get_running_loop().call_later(12, stub.allow_feedback.set)
    try:
        assert await asyncio.wait_for(handle.started(), 15) is None
        assert feedback[0].phase == "executing"
        stub.finish.set()
        assert (await handle.result()).success
    finally:
        release.cancel()


@pytest.mark.parametrize(
    ("loss", "timeout"), [("ack_timeout", 0.2), ("first_feedback", 20), ("feedback_gap", 5)]
)
async def test_no_resubmit_after_lost_confirmation(ros_action, monkeypatch, loss, timeout):
    client, stub = ros_action
    inject = AsyncMock()
    tasks = TaskManager({"wave": client}, EventBus(), 0.8, inject)
    loop = asyncio.get_running_loop()
    if loss == "ack_timeout":
        monkeypatch.setattr(motion_client, "REQUEST_TIMEOUT", timeout)
    else:
        stub.allow_ack.set()
    if loss == "feedback_gap":
        stub.allow_feedback.set()
        assert (await tasks.start_motion("wave", ""))["status"] == "accepted"
        await asyncio.sleep(1)
        started = loop.time()
        stub.handle.publish_feedback(Action.Feedback(phase="executing", progress=0.5))
        await until(lambda: tasks.status()["progress"] == 0.5)
        await until(lambda: tasks.status()["status"] == "unconfirmed", timeout + 3)
    else:
        started = loop.time()
        result = await asyncio.wait_for(tasks.start_motion("wave", ""), timeout + 3)
        assert result["status"] == "unconfirmed"
    assert loop.time() - started >= timeout
    assert "未确认" in tasks.status()["message"] and len(stub.goals) == 1
    assert await tasks.cancel_current(True) == {"status": "idle"}
    inject.assert_awaited_once()
    await tasks.close()


def test_unknown_ros_result_and_integer_profile(tmp_path):
    resp = Action.Impl.GetResultService.Response(status=GoalStatus.STATUS_UNKNOWN)
    with pytest.raises(MotionUnconfirmed, match="未确认"):
        motion_client.RosMotionHandle.decode(resp, motion_client.MOTION_ERRORS)
    profile = tmp_path / "example"
    profile.mkdir()
    (profile / "profile.md").write_text(
        '+++\nschema_version=1\nspeed_scale=1\ntools=["wave"]\n+++\nDemo'
    )
    speed = load_profile(tmp_path, "example").speed_scale
    assert Action.Goal(speed_scale=speed, check_fields=True).speed_scale == 1.0


async def test_result_transport_exception_reaches_task_history(ros_action, monkeypatch):
    client, stub = ros_action
    original = client.request

    def request(send, *args, **kwargs):
        if send.__name__ == "get_result_async":
            result = asyncio.get_running_loop().create_future()
            result.set_exception(RuntimeError("interrupted result transport"))
            return result
        return original(send, *args, **kwargs)

    monkeypatch.setattr(client, "request", request)
    stub.allow_ack.set()
    stub.allow_feedback.set()
    tasks = TaskManager({"wave": client}, EventBus(), 0.8, AsyncMock())
    await tasks.start_motion("wave", "")
    await until(lambda: tasks.status()["status"] == "unconfirmed")
    assert "interrupted result transport" in tasks.status()["message"]
    assert (await tasks.cancel_current(False))["status"] == "idle"
    await tasks.close()


async def test_discovery_loss_ends_wait_for_feedback():
    name = f"/conversation_review_{uuid4().hex}/motion"
    bridge = RosBridge(asyncio.get_running_loop())
    node = rclpy.create_node("conversation_discovery_test")
    bridge.executor.add_node(node)
    server = ActionServer(
        node,
        Action,
        name,
        lambda handle: Action.Result(),
        handle_accepted_callback=lambda handle: None,
    )
    try:
        action_type, _, field, errors = motion_client.CARE_ACTION
        client = motion_client.MotionClient(bridge, action_type, name, field, errors)
        handle = await client.submit(
            MotionGoal("wave", "", 0.8, "discovery"), lambda feedback: None
        )
        server.destroy()
        await until(lambda: not client.action.server_is_ready())
        with pytest.raises(MotionUnconfirmed, match="未确认"):
            await asyncio.wait_for(handle.started(), 1)
    finally:
        bridge.executor.remove_node(node)
        node.destroy_node()
        bridge.shutdown()


async def test_cancel_after_terminal_result_and_after_goal_expiry(ros_action):
    client, stub = ros_action
    stub.allow_ack.set()
    stub.allow_feedback.set()
    handle = await client.submit(MotionGoal("wave", "", 0.8, "finished"), lambda feedback: None)
    stub.finish.set()
    assert (await handle.result()).success
    await handle.cancel()  # ERROR_GOAL_TERMINATED while the server retains the result.
    async with asyncio.timeout(5):
        while True:
            result = await client.reply(client.request(handle.handle.get_result_async))
            if result.status == GoalStatus.STATUS_UNKNOWN:
                break
            await asyncio.sleep(0.05)
    with pytest.raises(MotionUnconfirmed, match="未确认"):
        await handle.cancel()  # ERROR_UNKNOWN_GOAL_ID after the server forgets it.
    assert stub.cancels == 0 and len(stub.goals) == 1


@pytest.mark.parametrize(
    "ros_action,target,field,reason",
    [
        (motion_client.CARE_ACTION, "salute", "motion_name", "safety_check_failed"),
        (motion_client.SKILL_ACTION, "pose_home", "skill_name", "planning_failed"),
    ],
    indirect=["ros_action"],
)
@pytest.mark.parametrize("outcome", ["success", "reject", "cancel"])
async def test_action_contract(ros_action, target, field, reason, outcome):
    client, stub = ros_action
    stub.allow_ack.set()
    stub.allow_feedback.set()
    if outcome == "reject":
        stub.early_error = 4  # Same wire value, different service-specific result.
    feedback = []
    handle = await client.submit(MotionGoal(target, "left", 0.8, "test"), feedback.append)
    (goal,) = stub.goals
    assert (getattr(goal, field), goal.side, goal.speed_scale, goal.request_id) == (
        target,
        "left",
        0.8,
        "test",
    )
    if outcome == "reject":
        assert await handle.started() == MotionResult(False, reason, "rejected")
        return
    assert await handle.started() is None and feedback[0].phase == "executing"
    if outcome == "cancel":
        await handle.cancel()
        await until(lambda: stub.handle.is_cancel_requested)
    stub.finish.set()
    expected = (
        MotionResult(False, "canceled", "stopped")
        if outcome == "cancel"
        else MotionResult(True, "ok", "")
    )
    assert await handle.result() == expected


async def test_demo_requires_skill_server(tmp_path, monkeypatch):
    # A private action name keeps this test independent of other ROS processes.
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node("care_only_test", context=context)
    care, _, field, errors = motion_client.CARE_ACTION
    name = f"/conversation_review_{uuid4().hex}/care"
    server = ActionServer(node, care, name, lambda handle: care.Result())
    monkeypatch.setattr(motion_client, "CARE_ACTION", (care, name, field, errors))
    skill, _, skill_field, skill_errors = motion_client.SKILL_ACTION
    monkeypatch.setattr(
        motion_client, "SKILL_ACTION", (skill, name + "/skill", skill_field, skill_errors)
    )
    monkeypatch.setenv("MEMORY_PATH", str(tmp_path / "facts.json"))
    try:
        with pytest.raises(RuntimeError, match=f"action server unavailable: {name}/skill"):
            await run(load_config(["--profile", "demo", "--backend", "scripted", "--text"]))
    finally:
        server.destroy()
        node.destroy_node()
        context.shutdown()

import asyncio
from unittest.mock import Mock

from openarm_control_msgs.msg import MotionManagerState
import pytest

from nurse_conversation.ports import RobotState
from nurse_conversation.robot import state_client


@pytest.mark.parametrize("enable_skills", [False, True])
async def test_merge_live_services_and_expire_independently(monkeypatch, enable_skills):
    subscriptions = {}
    ros = Mock()
    ros.node.create_subscription.side_effect = (
        lambda kind, topic, callback, qos: subscriptions.update({topic: callback})
    )
    ros.to_loop.side_effect = lambda fn, *args: fn(*args)
    client = state_client.StateClient(ros, enable_skills)
    changes = asyncio.Queue()
    client.on_change(changes.put_nowait)
    offline = client.latest()
    assert offline.state == "offline"
    assert set(subscriptions) == (
        {state_client.CARE_STATE, state_client.SKILL_STATE}
        if enable_skills
        else {state_client.CARE_STATE}
    )
    care = subscriptions[state_client.CARE_STATE]
    idle = MotionManagerState(state="idle", control_owner="moveit")
    monkeypatch.setattr(state_client, "STATE_TIMEOUT", 0.04)
    async with asyncio.timeout(2):
        if enable_skills:
            skill = subscriptions[state_client.SKILL_STATE]
            active = MotionManagerState(state="executing", motion_name="pose_home", request_id="s")
            skill(active)
            assert (await changes.get()).state == "executing"
            active.state = "stopping"
            skill(active)
            assert (await changes.get()).state == "stopping"
            care(idle)
            assert await changes.get() == RobotState("stopping", "pose_home", "s", "moveit", 0.0)
            active.progress = 0.5
            active.control_owner = "moveit"
            skill(active)
            assert changes.empty() and client.latest().progress == 0.5
        care(idle)
        assert (await changes.get()).state == "idle"
        assert await changes.get() == client.latest() == offline
        care(MotionManagerState(state="executing", motion_name="wave", request_id="w"))
        assert (await changes.get()).motion == "wave"
        if enable_skills:
            skill(idle)
            assert await changes.get() == RobotState("executing", "wave", "w", "moveit", 0.0)
        while (await changes.get()).state != "offline":
            pass

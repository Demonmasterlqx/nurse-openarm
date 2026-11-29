import asyncio
from unittest.mock import Mock

from openarm_control_msgs.msg import MotionManagerState
import pytest

from nurse_conversation.ports import MotionFeedback, MotionGoal, RobotState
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
        {"/joint_states", state_client.SKILL_STATE}
        if enable_skills
        else {"/joint_states"}
    )
    care = subscriptions["/joint_states"]
    idle = MotionManagerState(state="idle")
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
            assert changes.empty() and client.latest() == RobotState("stopping", "pose_home", "s", 0.0)
            active.progress = 0.5
            skill(active)
            assert changes.empty() and client.latest().progress == 0.5
        if enable_skills:
            await asyncio.sleep(.06)
            while not changes.empty():
                changes.get_nowait()
        else:
            care(idle)
            assert (await changes.get()).state == "idle"
            assert await changes.get() == client.latest() == offline
        goal = MotionGoal("wave", "", 1., "w")
        client.playback(goal, MotionFeedback("executing", 0., 0.))
        assert (await changes.get()).motion == "wave"
        if enable_skills:
            skill(idle)
            assert changes.empty() and client.latest() == RobotState("executing", "wave", "w", 0.0)
        client.finished(goal)
        while (await changes.get()).state != "offline":
            pass

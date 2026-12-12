import asyncio
import json
from unittest.mock import AsyncMock, Mock

import pytest

from nurse_conversation.ports import (
    MotionFeedback,
    MotionGoal,
    MotionResult,
    MotionUnconfirmed,
)
from nurse_conversation.robot.care_player import CarePlayer


@pytest.mark.parametrize("mode", ["finish", "cancel", "lost"])
async def test_local_player_lifecycle(tmp_path, mode):
    state = Mock()
    client = CarePlayer(state)
    executable = tmp_path / "player"
    executable.write_text(
        """#!/usr/bin/python3
import json, sys
assert sys.argv[1:] == ['salute', '--json', '--speed-scale', '0.5', '--side', 'left']
print(json.dumps(dict(phase='executing', progress=.2, elapsed=1.)), flush=True)
sys.stdin.read()
"""
        + {
            "finish": 'print(\'{"result":"ok","message":""}\')',
            "cancel": 'print(\'{"result":"canceled","message":"stopped"}\')',
            "lost": "sys.exit(1)",
        }[mode]
    )
    executable.chmod(0o755)
    client.executable = executable
    goal = MotionGoal("salute", "left", 0.5, "playback")
    updates = []
    handle = await client.submit(goal, updates.append)
    async with asyncio.timeout(5):
        assert await handle.started() is None
        assert updates == [MotionFeedback("executing", 0.2, 1.0)]
        state.playback.assert_called_once_with(goal, updates[0])
        if mode == "cancel":
            await client.close()
        else:
            await handle.cancel()
        if mode == "lost":
            with pytest.raises(MotionUnconfirmed):
                await handle.result()
        else:
            result = await handle.result()
            assert result == (
                MotionResult(True, "ok", "")
                if mode == "finish"
                else MotionResult(False, "canceled", "stopped")
            )
        state.finished.assert_called_once_with(goal)
    assert not client.handles


@pytest.mark.parametrize("prepared", [None, 0])
async def test_dance_player_rejects_missing_or_zero_duration(monkeypatch, prepared):
    process = asyncio.StreamReader()
    client_process = Mock(stdout=process, wait=AsyncMock(return_value=1))
    launch = AsyncMock(return_value=client_process)
    monkeypatch.setattr(asyncio, "create_subprocess_exec", launch)
    player = CarePlayer(Mock())
    player.executable = Mock()
    goal = MotionGoal("dance_02", "", 0.8, "duration")
    handle = await player.submit(goal, Mock())
    if prepared is not None:
        process.feed_data((json.dumps({"event": "prepared", "id": "02", "duration_s": prepared}) + "\n").encode())
    process.feed_data((json.dumps({"event": "scheduled", "id": "02"}) + "\n").encode())
    process.feed_eof()
    with pytest.raises(MotionUnconfirmed):
        await handle.result()


@pytest.mark.parametrize("mode", ["cancel", "finish", "lost", "reject"])
async def test_dance_player_task_lifecycle(tmp_path, mode):
    from nurse_conversation.event_bus import EventBus
    from nurse_conversation.task_manager import TaskManager
    from nurse_conversation.tools.registry import ToolRegistry

    player = CarePlayer(Mock())
    player.executable = tmp_path / "care_motion_player"
    executable = tmp_path / "dance_player"
    executable.write_text('''#!/usr/bin/python3
import json, signal, sys, time
assert sys.argv[1:] == ['all', '--speed-scale', '0.5']
def report(event, **data):
    print(json.dumps(dict(event=event, id=number, **data)), flush=True)
def stop(*_):
    report('arm_stop_sent')
    report('canceled', message='stopped')
    sys.exit(1)
signal.signal(signal.SIGTERM, stop)
number = '01'
mode = ''' + repr(mode) + '''
report('begin')
if mode == 'reject':
    report('failed', message='controller unavailable')
    sys.exit(1)
for index in range(1, 11):
    number = f'{index:02}'
    report('prepared', duration_s=60)
for index in range(1, 11):
    number = f'{index:02}'
    report('scheduled')
    report('pcm', score_s=12)
    if mode == 'cancel':
        signal.pause()
    report('complete')
    if mode == 'lost':
        break
''')
    executable.chmod(0o755)
    tasks = TaskManager({"dance_all": player, "wave": player}, EventBus(), 0.8, AsyncMock())
    ctx = Mock(tasks=tasks)
    registry = ToolRegistry(["dance", "cancel_motion", "get_task_status", "wave"])
    async with asyncio.timeout(5):
        try:
            result = await registry.call(ctx, "dance", {"number": "all"})
            if mode == "reject":
                assert result["status"] == "rejected"
                return
            if mode == "cancel":
                assert result["status"] == "accepted"
                while not tasks.status()["progress"]:
                    await asyncio.sleep(0.01)
                assert tasks.status()["progress"] == pytest.approx(12 / 600)
                assert (await registry.call(ctx, "wave", {}))["reason"] == "busy"
                assert (await registry.call(ctx, "cancel_motion", {}))["status"] == "canceled"
            while tasks.active:
                await asyncio.sleep(0.01)
            status = await registry.call(ctx, "get_task_status", {})
            assert status["motion"] == "dance_all"
            assert status["status"] == {"lost": "unconfirmed", "cancel": "canceled", "finish": "succeeded"}[mode]
            assert not player.handles
        finally:
            await player.close()
            await tasks.close()


async def test_only_catalogued_motions_and_sides(monkeypatch, tmp_path):
    from nurse_conversation.config import load_config
    from nurse_conversation.main import enabled_profile
    from nurse_conversation.ports import DANCES, MotionRefused
    from nurse_conversation.tools.registry import ToolRegistry

    monkeypatch.chdir(tmp_path)
    config = load_config(["--backend", "scripted", "--profile", "pipeline"])
    registry = ToolRegistry(enabled_profile(config).tools)
    assert {"wave", "salute", "hug", "move_arm", "dance", "cancel_motion"} <= set(registry.names())
    ctx = Mock(tasks=Mock(start_motion=AsyncMock(return_value={"status": "accepted"})))
    assert list(DANCES) == [f"{n:02d}" for n in range(1, 11)] + ["all"]
    for number in DANCES:
        await registry.call(ctx, "dance", {"number": number})
        ctx.tasks.start_motion.assert_awaited_with(f"dance_{number}", "")
    for pose in ("home", "hands_up"):
        for side in ("left", "right", "both"):
            await registry.call(ctx, "move_arm", {"pose": pose, "side": side})
            ctx.tasks.start_motion.assert_awaited_with(f"pose_{pose}", side)
    player = CarePlayer(Mock())
    for name in ("overstep", "以下犯上", "../player", "gripper", "handover", "stop", "11"):
        assert name not in str(registry.schemas())
        assert "error" in await registry.call(ctx, "dance", {"number": name})
        assert "error" in await registry.call(ctx, name, {})
        with pytest.raises(MotionRefused):
            await player.submit(MotionGoal(name, "", 0.5, "test"), Mock())
    with pytest.raises(MotionRefused):
        await player.submit(MotionGoal("dance_01", "", 0.4, "test"), Mock())

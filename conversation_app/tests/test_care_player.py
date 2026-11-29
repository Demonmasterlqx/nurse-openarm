import asyncio
from unittest.mock import Mock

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

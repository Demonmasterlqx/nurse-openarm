"""Run the installed ROS player with its system Python and forward its progress."""

import asyncio
import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix

from ..ports import (
    MotionFeedback,
    MotionRequestNotSent,
    MotionResult,
    MotionUnconfirmed,
)


class CarePlayer:
    def __init__(self, state):
        self.state = state
        self.handles = set()
        self.executable = (
            Path(get_package_prefix("openarm_care_motions"))
            / "lib/openarm_care_motions/care_motion_player"
        )

    async def submit(self, goal, on_feedback):
        args = [goal.motion, "--json", "--speed-scale", str(goal.speed_scale)]
        if goal.side:
            args += ["--side", goal.side]
        try:
            process = await asyncio.create_subprocess_exec(
                self.executable,
                *args,
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                env={**os.environ, "RCUTILS_LOGGING_USE_STDOUT": "0"},
            )
        except OSError as exc:
            raise MotionRequestNotSent(str(exc)) from exc

        def feedback(update):
            self.state.playback(goal, update)
            on_feedback(update)

        handle = PlayerHandle(process, feedback)
        self.handles.add(handle)

        def finished(_):
            self.handles.discard(handle)
            self.state.finished(goal)

        handle.outcome.add_done_callback(finished)
        return handle

    async def close(self):
        handles = list(self.handles)
        for handle in handles:
            await handle.cancel()
        await asyncio.gather(*(h.result() for h in handles), return_exceptions=True)


class PlayerHandle:
    def __init__(self, process, feedback):
        self.process = process
        self.first = asyncio.Event()
        self.outcome = asyncio.create_task(self.read(feedback))

    async def read(self, feedback):
        result = None
        try:
            async for line in self.process.stdout:
                data = json.loads(line)
                if "result" in data:
                    result = MotionResult(
                        data["result"] == "ok", data["result"], data["message"]
                    )
                else:
                    feedback(MotionFeedback(**data))
                    self.first.set()
            if result is None:
                raise MotionUnconfirmed("播放器已退出，执行及停稳未确认")
            return result
        except (ValueError, TypeError, KeyError) as exc:
            raise MotionUnconfirmed(f"播放器反馈无效：{exc}") from exc
        finally:
            self.process.stdin.close()
            await self.process.wait()
            self.first.set()

    async def started(self):
        await self.first.wait()
        return await self.result() if self.outcome.done() else None

    async def result(self):
        return await asyncio.shield(self.outcome)

    async def cancel(self):
        self.process.stdin.close()

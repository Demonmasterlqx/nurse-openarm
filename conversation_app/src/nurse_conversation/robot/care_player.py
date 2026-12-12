"""Run the installed ROS player with its system Python and forward its progress."""

import asyncio
import json
import os
import signal
from pathlib import Path

from ament_index_python.packages import get_package_prefix

from ..ports import (
    CARE_MOTIONS,
    DANCES,
    MotionFeedback,
    MotionRefused,
    MotionResult,
    MotionUnconfirmed,
)
from ..speech_gestures import MOTIONS as SPEECH_MOTIONS


class CarePlayer:
    def __init__(self, state):
        self.state = state
        self.handles = set()
        self.standby = None
        self.executable = (
            Path(get_package_prefix("openarm_care_motions"))
            / "lib/openarm_care_motions/care_motion_player"
        )

    def watch_speech(self, ros, interrupt, speed_scale):
        from openarm_care_motions.speech_guard import SpeechGuard

        self.guard = SpeechGuard(ros.node, lambda: ros.to_loop(interrupt))
        self.prime(speed_scale)

    def prime(self, speed_scale):
        self.standby = asyncio.create_task(self.warm_speech(speed_scale))

    async def warm_speech(self, speed_scale):
        args = ["speech", "--json", "--speed-scale", str(speed_scale)]
        process = await self.launch(self.executable, args)
        if await process.stdout.readline() == b'{"ready":true}\n':
            return process
        process.stdin.close()
        await process.wait()
        raise MotionRefused("语音动作播放器未就绪")

    async def launch(self, executable, args):
        try:
            return await asyncio.create_subprocess_exec(
                executable,
                *args,
                stdin=asyncio.subprocess.PIPE,
                stdout=asyncio.subprocess.PIPE,
                env={**os.environ, "RCUTILS_LOGGING_USE_STDOUT": "0"},
            )
        except OSError as exc:
            raise MotionRefused("动作播放器无法启动") from exc

    async def submit(self, goal, on_feedback):
        if goal.motion in SPEECH_MOTIONS and self.standby:
            try:
                process = await self.standby
            except MotionRefused:
                self.prime(goal.speed_scale)
                raise
            self.standby = None
        elif goal.motion in CARE_MOTIONS:
            executable = self.executable
            args = [goal.motion, "--json", "--speed-scale", str(goal.speed_scale)]
            if goal.side:
                args += ["--side", goal.side]
        elif goal.motion.startswith("dance_") and goal.motion[6:] in DANCES:
            if goal.speed_scale < 0.5:
                raise MotionRefused("舞蹈最低速度超过当前限制")
            executable = self.executable.with_name("dance_player")
            number = goal.motion[6:]
            speed = 1.0 if number == "02" or goal.speed_scale == 1.0 else 0.5
            args = [number, "--speed-scale", str(speed)]
        else:
            raise MotionRefused("没有这个动作")
        if goal.motion not in SPEECH_MOTIONS:
            process = await self.launch(executable, args)

        def feedback(update):
            self.state.playback(goal, update)
            on_feedback(update)

        if goal.motion in CARE_MOTIONS + SPEECH_MOTIONS:
            handle = PlayerHandle(process, feedback)
        else:
            handle = DanceHandle(process, feedback, number)
        self.handles.add(handle)

        def finished(_):
            self.handles.discard(handle)
            self.state.finished(goal)
            if goal.motion in SPEECH_MOTIONS:
                self.prime(goal.speed_scale)

        handle.outcome.add_done_callback(finished)
        return handle

    async def close(self):
        handles = list(self.handles)
        for handle in handles:
            await handle.cancel()
        await asyncio.gather(*(h.result() for h in handles), return_exceptions=True)
        if self.standby:
            try:
                process = await self.standby
            except MotionRefused:
                return
            process.stdin.close()
            await process.wait()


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

    def authorize(self, goal, deadline):
        self.process.stdin.write(f"{goal.motion} {goal.side} {deadline}\n".encode())

    def revoke(self):
        self.process.stdin.close()

    async def cancel(self):
        self.revoke()


class DanceHandle(PlayerHandle):
    """The player owns the ROS goal and performs a controlled stop on SIGTERM."""

    def __init__(self, process, feedback, number):
        self.numbers = [n for n in DANCES if n != "all"] if number == "all" else [number]
        super().__init__(process, feedback)

    async def cancel(self):
        try:
            self.process.send_signal(signal.SIGTERM)
        except ProcessLookupError:
            pass  # The terminal event determines the result.

    async def read(self, feedback):
        completed = 0
        elapsed = 0.0
        terminal = None
        durations = []
        try:
            async for line in self.process.stdout:
                data = json.loads(line)
                event = data["event"]
                if event in {"failed", "canceled"}:
                    terminal = MotionResult(False, event, data.get("message", ""))
                elif event == "prepared":
                    if len(durations) >= len(self.numbers) or data["id"] != self.numbers[len(durations)]:
                        raise ValueError("unexpected dance number")
                    duration = float(data["duration_s"])
                    if duration <= 0:
                        raise ValueError("invalid dance duration")
                    durations.append(duration)
                elif event in {"scheduled", "pcm", "complete"}:
                    if completed >= len(self.numbers) or data["id"] != self.numbers[completed]:
                        raise ValueError("unexpected dance number")
                    if not durations:
                        raise ValueError("missing dance durations")
                    total = sum(durations)
                    if event == "complete":
                        completed += 1
                        elapsed = sum(durations[:completed])
                    else:
                        elapsed = sum(durations[:completed]) + data.get("score_s", 0.0)
                    feedback(MotionFeedback("executing", elapsed / total, elapsed))
                    self.first.set()
                elif event == "arm_stop_sent":
                    if not durations:
                        raise ValueError("missing dance durations")
                    feedback(MotionFeedback("stopping", elapsed / sum(durations), elapsed))
        except (ValueError, TypeError, KeyError) as exc:
            await self.cancel()
            raise MotionUnconfirmed("舞蹈反馈无效，停稳未确认") from exc
        finally:
            self.process.stdin.close()
            code = await self.process.wait()
            self.first.set()
        if terminal is not None:
            return terminal
        if code == 0 and completed == len(self.numbers) and len(durations) == len(self.numbers):
            return MotionResult(True, "ok", "")
        raise MotionUnconfirmed("舞蹈播放器退出，执行及停稳未确认")

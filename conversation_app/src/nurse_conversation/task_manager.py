"""Track this session's motion goals through their action results."""

import asyncio
import time
from collections.abc import Mapping
from dataclasses import asdict, dataclass
from uuid import uuid4

from . import events
from .event_bus import EventBus
from .ports import (
    Inject,
    MotionGoal,
    MotionPort,
    MotionRefused,
    MotionRequestNotSent,
    MotionResult,
    MotionUnconfirmed,
    RobotStatePort,
)


STOP_TIMEOUT = 5.0


@dataclass
class MotionTask:
    task_id: str
    motion: str
    side: str
    started_at: float
    status: str = "starting"
    phase: str = ""
    progress: float = 0.0
    reason: str = ""
    message: str = ""
    finished_at: float | None = None


@dataclass
class ActiveGoal:
    # Cancellation may arrive before ROS answers send_goal_async.
    handle: asyncio.Future
    finished: asyncio.Future
    cancel_request: asyncio.Task | None = None
    announce_cancel: bool = False


class TaskManager:
    def __init__(
        self, ports: Mapping[str, MotionPort], bus: EventBus, speed_scale: float, inject: Inject,
        state: RobotStatePort | None = None,
    ):
        self.ports, self.bus, self.speed_scale, self.inject = ports, bus, speed_scale, inject
        self.state = state
        self.gestures = None
        self.history: dict[str, MotionTask] = {}
        self.active: dict[str, ActiveGoal] = {}
        self.watchers: set[asyncio.Task] = set()

    async def start_motion(self, motion: str, side: str) -> dict:
        if self.gestures:
            refused = await self.gestures.stop()
            if refused:
                return refused
        if self.active or (self.state and self.state.latest().state in {"executing", "stopping"}):
            return {"status": "rejected", "reason": "busy", "message": "双臂还在执行其他动作"}
        port = self.ports[motion]
        loop = asyncio.get_running_loop()
        task_id = uuid4().hex
        task = MotionTask(task_id, motion, side, time.time())
        self.history[task_id] = task
        active = self.active[task_id] = ActiveGoal(loop.create_future(), loop.create_future())
        self.bus.publish(events.MotionStarting(task_id, motion, side, t=task.started_at))
        pending = []

        def feedback(update):
            if task.status == "starting":
                pending.append(update)
            elif task.status == "running":
                task.phase, task.progress = update.phase, update.progress
                self.bus.publish(
                    events.MotionProgress(task_id, update.phase, update.progress, update.elapsed)
                )

        try:
            handle = await port.submit(
                MotionGoal(motion, side, self.speed_scale, task_id), feedback
            )
            active.handle.set_result(handle)
            early = await handle.started()
        except (MotionUnconfirmed, MotionRefused) as exc:
            if not active.handle.done():
                active.handle.set_result(None)
            reason = "unconfirmed" if isinstance(exc, MotionUnconfirmed) else "refused"
            early = MotionResult(False, reason, str(exc))
        if early is not None and not early.success:
            return await self._finish(task, early)
        task.status = "running"
        self.bus.publish(events.MotionAccepted(task_id, motion, side))
        for update in pending:
            feedback(update)
        self._watch(self._follow(task, handle))
        return {"status": "accepted", "task_id": task_id}

    def _watch(self, job):
        watcher = asyncio.create_task(job)
        self.watchers.add(watcher)
        watcher.add_done_callback(self._watcher_done)

    def _watcher_done(self, watcher):
        self.watchers.discard(watcher)
        if not watcher.cancelled() and (error := watcher.exception()) is not None:
            watcher.get_loop().call_exception_handler(
                {
                    "message": "motion result notification failed",
                    "exception": error,
                    "task": watcher,
                }
            )

    async def _follow(self, task, handle):
        try:
            result = await handle.result()
        except MotionUnconfirmed as exc:
            result = MotionResult(False, "unconfirmed", f"执行及停稳状态未确认：{exc}")
        await self._finish(task, result)

    async def _finish(self, task, result):
        active = self.active.pop(task.task_id)
        task_id = task.task_id
        task.finished_at, task.message, task.phase = time.time(), result.message, ""
        task.reason = result.error if not result.success else ""
        if result.success:
            task.status, task.progress = "succeeded", 1.0
            event = events.MotionCompleted(task_id)
            text, respond = "我已经做完这个动作了。", False
        elif result.error == "canceled":
            task.status = "canceled"
            event = events.MotionCanceled(task_id)
            text, respond = "我已经停下来了。", active.announce_cancel
        elif task.status == "starting" and result.error != "unconfirmed":
            task.status = "rejected"
            event = events.MotionRejected(
                task_id,
                task.motion,
                task.side,
                task.started_at,
                task.reason,
                task.message,
                t=task.finished_at,
            )
            text, respond = "为了安全，我现在没法做这个动作。", True
        else:
            task.status = "unconfirmed" if result.error == "unconfirmed" else "failed"
            event = events.MotionFailed(task_id, task.reason, task.message)
            text = "我还无法确认手臂是否停稳，请先保持距离。" if task.status == "unconfirmed" else "我没能做完这个动作。"
            respond = True
        self.bus.publish(event)
        if task.reason == "safety_check_failed":
            self.bus.publish(events.SafetyTriggered(task_id, task.message))
        reply = {"status": task.status, "task_id": task_id}
        if task.status in {"failed", "rejected", "unconfirmed"}:
            reply.update(reason=task.reason, message=task.message)
        active.finished.set_result(reply)
        if task.status != "rejected" or task.reason == "safety_check_failed":
            await self.inject(text, respond)
        if task.status == "rejected":
            return {"status": "rejected", "reason": task.reason, "message": task.message}
        return reply

    async def _cancel(self, task_id, active, announce):
        handle = await asyncio.shield(active.handle)
        try:
            if handle is not None and not active.finished.done():
                active.announce_cancel = announce
                await handle.cancel()
            async with asyncio.timeout(STOP_TIMEOUT):
                return await asyncio.shield(active.finished)
        except (MotionRefused, MotionUnconfirmed, TimeoutError) as exc:
            if active.finished.done():
                return active.finished.result()
            if isinstance(exc, (MotionRefused, MotionRequestNotSent)):
                active.cancel_request, active.announce_cancel = None, False
            if isinstance(exc, MotionRefused):
                return {"status": "cancel_rejected", "task_id": task_id, "message": str(exc)}
            message = "取消后停稳结果未确认"
            if not isinstance(exc, TimeoutError):
                message += f"：{exc}"
            if announce:
                self._watch(self.inject("我还无法确认手臂是否停稳，请先保持距离。", True))
            return {"status": "unconfirmed", "task_id": task_id, "message": message}

    async def cancel_current(self, announce: bool, task_id: str = "") -> dict:
        if self.gestures and (not task_id or task_id == self.gestures.request_id):
            stopped = await self.gestures.stop(cancel=True)
            if stopped and (task_id or not self.active or stopped["status"] != "canceled"):
                return stopped
        targets = [task_id] if task_id else list(self.active)
        requests = []
        for key in targets:
            active = self.active.get(key)
            if active is not None:
                if active.cancel_request is None:
                    active.cancel_request = asyncio.create_task(self._cancel(key, active, announce))
                requests.append(asyncio.shield(active.cancel_request))
        if not requests:
            return {"status": "idle"}
        replies = await asyncio.gather(*requests)
        if len(replies) == 1:
            return replies[0]
        return {"results": replies}

    def status(self, task_id: str = "") -> dict:
        key = task_id or next(reversed(self.history), "")
        return asdict(self.history[key]) if key in self.history else {"status": "none"}

    def snapshot(self) -> list[dict]:
        return [self.status(key) for key in reversed(self.history)]

    async def close(self):
        if self.gestures:
            await self.gestures.close()
        workers = [
            *self.watchers,
            *(a.cancel_request for a in self.active.values() if a.cancel_request),
        ]
        for worker in workers:
            worker.cancel()
        await asyncio.gather(*workers, return_exceptions=True)

"""Background motion tasks: one goal in flight, history kept for queries."""

import asyncio
import time
from dataclasses import dataclass, fields
from uuid import uuid4

from . import events
from .event_bus import EventBus
from .ports import Inject, MotionGoal, MotionHandle, MotionPort


@dataclass
class MotionTask:
    task_id: str  # also the goal's request_id
    motion: str
    side: str
    status: str  # "starting" | "running" | "succeeded" | "failed" | "canceled" | "rejected"
    phase: str
    progress: float
    message: str
    started_at: float
    finished_at: float | None
    handle: MotionHandle | None


class TaskManager:
    """Owns the life cycle of motion goals sent on behalf of tools and the UI.

    There is no queue: Motion Manager runs one motion at a time and refuses the
    rest, and the refusal is passed back to the model unchanged.

    Outcome reporting via `inject` (wired to ConversationBackend.inject):
      succeeded          -> respond=False  ("<motion> 已完成")
      failed             -> respond=True
      safety triggered   -> respond=True
    canceled           -> respond=announce of the cancel_current() call that
                          caused it (False from the tool, which already answers
                          the model; True from the Web UI)

    Every state change publishes the matching Motion* event on the bus.
    """

    def __init__(self, motion: MotionPort, bus: EventBus, speed_scale: float) -> None:
        self.motion = motion
        self.bus = bus
        self.speed_scale = speed_scale
        self.history: dict[str, MotionTask] = {}
        self.watchers: dict[str, asyncio.Task] = {}
        self.cancel_announcements: dict[str, bool] = {}

    def bind_inject(self, inject: Inject) -> None:
        """Set after the backend exists; main.py calls this once before run()."""
        self.inject = inject

    async def start_motion(self, motion: str, side: str) -> dict:
        """Submit a goal and wait until it starts or is refused.

        Returns {"status": "accepted", "task_id": ...} or
        {"status": "rejected", "reason": <MOTION_ERRORS value>, "message": ...}.
        Then follows the goal in a background asyncio task until its result.
        """
        task_id = uuid4().hex
        task = MotionTask(task_id, motion, side, "starting", "", 0.0, "", time.time(), None, None)
        self.history[task_id] = task
        pending = []

        def feedback(update):
            if task.status == "starting":
                pending.append(update)
            elif task.status == "running":
                task.phase, task.progress = update.phase, update.progress
                self.bus.publish(
                    events.MotionProgress(task_id, update.phase, update.progress, update.elapsed)
                )

        goal = MotionGoal(motion, side, self.speed_scale, task_id)
        try:
            task.handle = await self.motion.submit(goal, feedback)
            early = await task.handle.started()
        except RuntimeError as exc:
            task.status, task.message, task.finished_at = (
                "failed",
                str(exc),
                time.time(),
            )
            self.bus.publish(events.MotionFailed(task_id, "controller_failed", str(exc)))
            raise
        if early is not None and not early.success:
            task.handle = None
            task.status, task.message, task.finished_at = (
                "rejected",
                early.message,
                time.time(),
            )
            self.bus.publish(events.MotionRejected(task_id, motion, early.error, early.message))
            if early.error == "safety_check_failed":
                self.bus.publish(events.SafetyTriggered(task_id, early.message))
                await self.inject(f"{motion} 安全检查失败：{early.message}", True)
            return {
                "status": "rejected",
                "reason": early.error,
                "message": early.message,
            }
        task.status = "running"
        self.bus.publish(events.MotionAccepted(task_id, motion, side))
        for update in pending:
            feedback(update)
        self.watchers[task_id] = asyncio.create_task(self._follow(task))
        return {"status": "accepted", "task_id": task_id}

    async def _follow(self, task):
        task_id = task.task_id
        try:
            result = await task.handle.result()
            task.finished_at, task.message, task.phase = time.time(), result.message, ""
            if result.success:
                task.status, task.progress = "succeeded", 1.0
                event = events.MotionCompleted(task_id)
                text, respond = f"{task.motion} 已完成", False
            elif result.error == "canceled":
                task.status = "canceled"
                event = events.MotionCanceled(task_id)
                text, respond = (
                    f"{task.motion} 已取消",
                    self.cancel_announcements.get(task_id, False),
                )
            else:
                task.status = "failed"
                event = events.MotionFailed(task_id, result.error, result.message)
                text, respond = f"{task.motion} 失败：{result.message}", True
                if result.error == "safety_check_failed":
                    self.bus.publish(events.SafetyTriggered(task_id, result.message))
            self.bus.publish(event)
            await self.inject(text, respond)
        finally:
            task.handle = None
            self.watchers.pop(task_id)
            self.cancel_announcements.pop(task_id, None)

    async def cancel_current(self, announce: bool) -> dict:
        """Cancel the running task and wait for its result.

        Returns {"status": "canceled", "task_id": ...}, or
        {"status": "idle"} when nothing is running.
        """
        task = next((t for t in reversed(self.history.values()) if t.status == "running"), None)
        if task is None:
            return {"status": "idle"}
        watcher = self.watchers[task.task_id]
        if task.task_id not in self.cancel_announcements:
            self.cancel_announcements[task.task_id] = announce
            await task.handle.cancel()
        await asyncio.shield(watcher)
        if task.status == "canceled":
            return {"status": "canceled", "task_id": task.task_id}
        return {"status": "idle"}

    def status(self, task_id: str = "") -> dict:
        """Task as a dict without `handle`; latest task when task_id is empty;
        {"status": "none"} when there is no such task."""
        key = task_id or next(reversed(self.history), "")
        if key not in self.history:
            return {"status": "none"}
        return {
            f.name: getattr(self.history[key], f.name)
            for f in fields(MotionTask)
            if f.name != "handle"
        }

    def snapshot(self) -> list[dict]:
        """All tasks of this run, newest first, for the Web UI."""
        return [self.status(key) for key in reversed(self.history)]

    async def close(self):
        """Detach result listeners when the session ends; accepted robot goals continue."""
        watchers = list(self.watchers.values())
        for watcher in watchers:
            watcher.cancel()
        await asyncio.gather(*watchers, return_exceptions=True)

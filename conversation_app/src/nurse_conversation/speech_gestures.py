"""One revocable, low-priority arm accent per eligible playback window."""

import asyncio
import logging
from itertools import cycle
from time import monotonic
from uuid import uuid4

from . import dialogue_log, events
from .ports import MotionGoal, MotionRefused, MotionUnconfirmed
from .task_manager import STOP_TIMEOUT


MOTIONS = ("speech_beat", "speech_open", "speech_ease")
LEAD_IN = 0.65
START_WINDOW = 3.0
OUTPUT_GAP = 0.20
COOLDOWN = 18.0
logger = logging.getLogger(__name__)


def enabled(config):
    return config.profile == "nurse" and not config.text_mode and config.backend in {"qwen", "pipeline"}


class SpeechGestures:
    def __init__(self, tasks, player, output):
        self.tasks, self.player, self.output = tasks, player, output
        self.motions = cycle(MOTIONS)
        self.sides = cycle(("right", "left"))
        self.listening = self.revoked = self.unconfirmed = False
        self.authorized = False
        self.power_blocked = False
        self.disabled_request = None
        self.rearm_confirmed = False
        self.next_at = 0.0
        self.timer = self.worker = self.handle = None
        self.request_id = ""
        self.cancel_epoch = 0
        tasks.bus.add_listener(self.observe)

    def check_readiness(self):
        if self.unconfirmed and not self.rearm_confirmed:
            return False
        if self.power_blocked or self.tasks.active or self.tasks.state.latest().state != "idle":
            return False
        if not self.player.guard.ready():
            return False
        self.unconfirmed = self.rearm_confirmed = False
        return True

    def available(self):
        return not self.listening and self.check_readiness()

    def observe_rearm(self, event):
        if self.power_blocked:
            self.rearm_confirmed = False
        if (event.feedback_only or event.status != "confirmed" or not event.request_id
                or event.matched != ("left", "right")):
            return
        if event.enable is False and event.left == event.right == "disabled":
            self.disabled_request = event.request_id
        elif event.enable is True and event.left == event.right == "enabled":
            if self.unconfirmed and self.disabled_request and event.request_id != self.disabled_request:
                self.rearm_confirmed = True
            self.disabled_request = None

    def observe(self, event):
        if isinstance(event, events.AssistantSpeechStarted):
            if not self.timer and not self.worker and monotonic() >= self.next_at and self.available():
                self.timer = asyncio.get_running_loop().call_later(LEAD_IN, self.begin)
        elif isinstance(event, events.UserSpeechEnded):
            self.listening = False
        elif isinstance(event, events.UserSpeechStarted):
            self.listening = True
            self.interrupt()
        elif isinstance(event, events.DriveStatus):
            self.power_blocked = (
                event.enable is False or event.status not in {"idle", "confirmed"}
                or event.left != "enabled" or event.right != "enabled"
            )
            if self.authorized or self.unconfirmed:
                self.observe_rearm(event)
            if self.power_blocked:
                self.interrupt()
        elif isinstance(event, events.AssistantSpeechEnded) or (
            isinstance(event, events.BackendStatus) and not event.connected
        ):
            self.interrupt()

    def begin(self):
        self.timer = None
        if self.available() and self.playing():
            self.next_at = monotonic() + COOLDOWN
            self.revoked = False
            self.request_id = uuid4().hex
            self.worker = asyncio.create_task(self.play(monotonic() + START_WINDOW))
            self.monitor()

    def playing(self):
        return monotonic() - self.output.last_output <= OUTPUT_GAP

    def monitor(self):
        if not self.playing() or not self.player.guard.ready():
            self.interrupt()
        else:
            self.timer = asyncio.get_running_loop().call_later(0.05, self.monitor)

    async def play(self, deadline):
        trace = None
        try:
            if self.revoked or not self.available():
                return
            goal = MotionGoal(next(self.motions), next(self.sides), self.tasks.speed_scale, self.request_id)
            trace = dialogue_log.speech_motion(goal)
            self.handle = await self.player.submit(goal, lambda update: None)
            if self.revoked or not self.available() or not self.playing() or monotonic() >= deadline:
                self.handle.revoke()
            else:
                self.disabled_request = None
                self.handle.authorize(goal, deadline)
                self.authorized = True
            result = await self.handle.result()
            if result.error == "unconfirmed":
                raise MotionUnconfirmed(result.message)
            trace.finish(status="succeeded" if result.success else result.error,
                         reason=result.error, message=result.message)
        except MotionRefused as exc:
            trace.finish(status="rejected", message=str(exc))
            logger.info("Speech gesture skipped: %s", exc)
        except MotionUnconfirmed as exc:
            if self.authorized:
                trace.finish(status="unconfirmed", message=str(exc))
                self.unconfirmed = True
                logger.error("Speech gesture stop unconfirmed: %s", exc)
            else:
                trace.finish(status="skipped", message=str(exc))
        finally:
            if trace:
                trace.finish(status="incomplete")
            if self.timer:
                self.timer.cancel()
                self.timer = None
            self.worker = self.handle = None
            self.authorized = False
            self.request_id = ""

    def interrupt(self):
        self.revoked = True
        if self.timer:
            self.timer.cancel()
            self.timer = None
        if self.handle:
            self.handle.revoke()

    async def stop(self, *, cancel=False):
        if cancel:
            self.cancel_epoch += 1
        epoch = self.cancel_epoch
        self.next_at = monotonic() + COOLDOWN
        pending = self.timer or self.worker
        self.interrupt()
        if self.authorized:
            try:
                async with asyncio.timeout(STOP_TIMEOUT):
                    await asyncio.shield(self.worker)
            except TimeoutError:
                return {"status": "unconfirmed", "message": "手臂停稳未确认"}
        if self.unconfirmed and (pending or not self.check_readiness()):
            return {"status": "unconfirmed", "message": "手臂停稳未确认"}
        if epoch != self.cancel_epoch or (cancel and pending):
            return {"status": "canceled"}
        if pending and (self.power_blocked or not self.player.guard.ready()):
            return {"status": "rejected", "reason": "busy", "message": "双臂暂不可用"}

    async def close(self):
        self.tasks.bus.remove_listener(self.observe)
        await self.stop()
        if self.worker:
            await asyncio.shield(self.worker)

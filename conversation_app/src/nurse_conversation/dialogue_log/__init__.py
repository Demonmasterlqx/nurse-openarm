"""Public dialogue, provider operations and executed tools for one app run."""

import asyncio
from contextlib import contextmanager
from contextvars import ContextVar
from time import monotonic
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

from .. import events
from .privacy import diagnostic, secrets
from .storage import Writer

current = ContextVar("dialogue_log", default=None)
parent = ContextVar("dialogue_call", default={})
MOTION_END = {
    events.MotionRejected: "rejected", events.MotionCompleted: "succeeded",
    events.MotionFailed: "failed", events.MotionCanceled: "canceled",
}


class Span:
    def __init__(self, log, kind, refs, *, missing_start=False, **fields):
        self.log, self.kind, self.refs = log, kind, refs
        if log:
            self.started = None if missing_start else monotonic()
            log.active.add(self)
            if missing_start:
                self.refs = {**refs, "missing_start": True}
            else:
                log.write(kind + "_start", **refs, **fields)

    def finish(self, **fields):
        if self.log and self in self.log.active:
            self.log.active.remove(self)
            if self.started is not None:
                fields["duration_ms"] = round((monotonic() - self.started) * 1000, 2)
            self.log.write(self.kind + "_result", **self.refs, **fields)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, traceback):
        if exc_type in (asyncio.CancelledError, GeneratorExit):
            self.finish(status="interrupted")
        elif exc_type:
            self.finish(status="failed", error=exc_type.__name__)
        else:
            self.finish(status="incomplete")


def model(role, *, turn=None, item_id=None, **fields):
    log = current.get()
    refs = {**parent.get(), "model_id": uuid4().hex, "role": role}
    if log:
        if role == "asr" and turn is None:
            turn = log.next_turn()
        refs["turn"] = turn if turn is not None else refs.get("turn", log.turn)
        if item_id:
            refs["item_id"] = item_id
            log.link(item_id, refs)
    return Span(log, "model", refs, **fields)


def wire_call(request, call_id, name, arguments, **fields):
    if request and (log := request.log):
        refs = {"turn": request.refs["turn"], "model_id": request.refs["model_id"],
                "call_id": call_id, "name": name}
        log.calls[call_id] = Span(log, "provider_tool", refs, arguments=arguments, **fields)


def wire_result(call_id, result, **fields):
    if (log := current.get()) and (call := log.calls.pop(call_id, None)):
        call.finish(result=result, **fields)


def skipped(call):
    if log := current.get():
        log.write("tool_skipped", **log.tool_refs(call.call_id, call.name),
                  arguments=call.arguments, status="interrupted")


@contextmanager
def execution(call):
    log = current.get()
    if not log:
        yield
        return
    refs = log.tool_refs(call.call_id, call.name)
    token = parent.set(refs)
    try:
        yield
    except BaseException as exc:
        if span := log.tools.pop(call.call_id, None):
            span.finish(status="interrupted" if isinstance(exc, asyncio.CancelledError) else "failed",
                        error=type(exc).__name__)
        raise
    finally:
        parent.reset(token)


def injection(text, respond):
    if log := current.get():
        log.write("notification", **parent.get(), text=text, respond=respond)


def chat_input(messages):
    if not messages or not current.get():
        return {}
    message = messages[-1]
    role = message["role"]
    if role == "tool":
        return {"trigger": role, "input_call_id": message["tool_call_id"]}
    content = message.get("content")
    if isinstance(content, list):
        content = [part["text"] for part in content if part.get("type") == "text"]
    return {"trigger": role, "input_text": content}


def link(item_id, request=None):
    if log := current.get():
        log.link(item_id, request.refs if request else {"turn": log.turn, **parent.get()})


def voice_turn():
    if log := current.get():
        log.turn = log.next_turn()
        return log.turn


def input_turn(item_id=None):
    if log := current.get():
        if item_id in log.items:
            log.turn = log.items[item_id]["turn"]
        return log.turn


@contextmanager
def recognition(item_id):
    log = current.get()
    if not log or item_id not in log.items:
        yield
        return
    refs = log.items[item_id]
    token = parent.set({"turn": refs["turn"], "input_item_id": item_id})
    try:
        yield
    finally:
        parent.reset(token)


def gate_decision(item_id, mode, decision, applicable):
    if log := current.get():
        log.write("interrupt_decision", **log.items.get(item_id, {}), item_id=item_id,
                  mode=mode, decision=decision, applicable=applicable)


def late_asr(item_id, text):
    if (log := current.get()) and item_id in log.items:
        log.write("late_output", **log.items[item_id], item_id=item_id, role="asr", text=text)


def speech_motion(goal):
    log = current.get()
    refs = {"task_id": goal.request_id, "motion": goal.motion, "side": goal.side,
            "origin": "speech_gesture", **parent.get()}
    if log:
        refs.setdefault("turn", log.turn)
    return Span(log, "motion", refs)


class DialogueLog:
    def __init__(self, config, profile):
        self.config, self.profile = config, profile
        self.turn = 0
        self.allocated = 0
        self.active = set()
        self.calls, self.tools, self.motions = {}, {}, {}
        self.items, self.assistance = {}, {}
        self.playback = None

    async def __aenter__(self):
        config = self.config
        self.writer = Writer(config.dialogue_log_dir, secrets(config))
        self.token = current.set(self)
        settings = {}
        if config.qwen:
            query = parse_qs(urlsplit(config.qwen.url).query)
            settings = dict(model=query.get("model", ["qwen"])[0], voice=config.qwen.voice)
        elif config.backend == "realtime":
            settings = dict(model=config.realtime_model)
        elif config.backend in {"chat", "pipeline"}:
            settings = dict(model=config.chat_model, temperature=config.chat_temperature)
        self.write("session_start", profile=self.profile.name, tools=self.profile.tools,
                   text_mode=config.text_mode, **settings)
        return self

    async def __aexit__(self, exc_type, exc, traceback):
        current.reset(self.token)
        for span in tuple(self.active):
            span.finish(status="incomplete")
        self.write("session_end", reason=exc_type.__name__ if exc_type else "closed",
                   lost=self.writer.lost)
        await self.writer.close()

    def write(self, kind, *, turn=None, **fields):
        self.writer.put(kind, dict(backend=self.config.backend, turn=self.turn if turn is None else turn,
                                   **fields))

    def next_turn(self):
        self.allocated += 1
        return self.allocated

    def link(self, item_id, refs):
        self.items[item_id] = {key: refs[key] for key in ("turn", "model_id", "name", "call_id") if key in refs}
        if len(self.items) > 1024:
            del self.items[next(iter(self.items))]

    def tool_refs(self, call_id, name):
        if call := self.calls.get(call_id):
            return call.refs
        return {"turn": self.turn, **self.items.get(call_id, {}), "call_id": call_id, "name": name}

    def __call__(self, event):
        refs = parent.get()
        if isinstance(event, events.TranscriptDelta):
            if not event.final or event.role not in {"user", "assistant"}:
                return
            if event.role == "user":
                refs = self.items.get(event.item_id)
                source = "voice" if refs or event.replace else "typed"
                if refs is None:
                    if not (self.config.qwen and event.replace):
                        self.turn = self.next_turn()
                    refs = {"turn": self.turn}
            else:
                refs = refs or self.items.get(event.item_id, {})
                source = "speech_tool" if refs.get("name") == "speak" else "backend"
            self.write("transcript", **refs, role=event.role, item_id=event.item_id, text=event.text, source=source)
        elif isinstance(event, events.ToolCallRequested):
            refs = self.tool_refs(event.call_id, event.name)
            self.tools[event.call_id] = Span(self, "tool", refs, arguments=event.arguments)
        elif isinstance(event, events.ToolCallFinished):
            if span := self.tools.pop(event.call_id, None):
                span.finish(result=event.result)
            else:
                self.write("tool_result", **self.tool_refs(event.call_id, event.name),
                           missing_start=True, result=event.result)
        elif isinstance(event, events.MotionStarting):
            self.motions[event.task_id] = Span(self, "motion", {
                "turn": self.turn, **refs, "task_id": event.task_id, "motion": event.motion, "side": event.side,
            })
        elif isinstance(event, events.MotionAccepted):
            if span := self.motions.get(event.task_id):
                self.write("motion_accepted", **span.refs)
        elif type(event) in MOTION_END:
            result = {"status": MOTION_END[type(event)]}
            if isinstance(event, (events.MotionFailed, events.MotionRejected)):
                result.update(reason=event.reason, message=event.message)
                if event.reason == "unconfirmed":
                    result["status"] = "unconfirmed"
            if span := self.motions.pop(event.task_id, None):
                span.finish(**result)
            else:
                self.write("motion_result", task_id=event.task_id, missing_start=True, **result)
        elif isinstance(event, events.AssistantSpeechStarted):
            self.playback = Span(self, "playback", {"turn": self.turn, **refs})
        elif isinstance(event, events.AssistantSpeechEnded):
            if self.playback:
                self.playback.finish(status="interrupted" if event.interrupted else "spoken")
                self.playback = None
            else:
                self.write("playback_result", missing_start=True, interrupted=event.interrupted)
        elif isinstance(event, events.BackendStatus):
            self.write("backend", connected=event.connected, detail=diagnostic(event.detail))
        elif isinstance(event, events.ResponseError):
            self.write("response_error", message="provider error" if self.config.backend == "realtime"
                       else diagnostic(event.message))
        elif isinstance(event, events.CaregiverCalled):
            self.assistance[event.call_id] = {"turn": self.turn, **refs}
            self.write("caregiver", **refs, caregiver_id=event.call_id, reason=event.reason,
                       urgency=event.urgency, delivered=event.delivered, message=event.message)
        elif isinstance(event, events.CaregiverAcknowledged):
            self.write("caregiver_ack", **self.assistance.pop(event.call_id, {}), caregiver_id=event.call_id)
        elif isinstance(event, events.DriveStatus) and event.feedback_only:
            self.write("DriveFeedback", left=event.left, right=event.right)
        elif isinstance(event, (events.CameraCaptured, events.MemoryChanged, events.SafetyTriggered, events.RobotStateChanged,
                                events.UserSpeechStarted, events.UserSpeechEnded, events.DriveStatus)):
            fields = vars(event).copy()
            del fields["t"]
            self.write(type(event).__name__, **refs, **fields)

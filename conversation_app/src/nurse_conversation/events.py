"""Events shared by the core, the adapters and the Web UI.

Every event is a frozen dataclass. `to_json()` is the wire format the Web UI
receives, so renaming a field here is a protocol change (see ui/PROTOCOL.md).
"""

from dataclasses import asdict, dataclass, field
import time


@dataclass(frozen=True)
class Event:
    t: float = field(default_factory=time.time, kw_only=True)


# --- speech -----------------------------------------------------------------


@dataclass(frozen=True)
class UserSpeechStarted(Event):
    pass


@dataclass(frozen=True)
class UserSpeechEnded(Event):
    pass


@dataclass(frozen=True)
class AssistantSpeechStarted(Event):
    pass


@dataclass(frozen=True)
class AssistantSpeechEnded(Event):
    interrupted: bool


@dataclass(frozen=True)
class TranscriptDelta(Event):
    """`item_id` groups deltas of one utterance; `final` closes it."""

    role: str  # "user" | "assistant" | "system"
    item_id: str
    text: str
    final: bool
    replace: bool = False


# --- backend ----------------------------------------------------------------


@dataclass(frozen=True)
class ResponseError(Event):
    message: str


@dataclass(frozen=True)
class BackendStatus(Event):
    connected: bool
    detail: str


# --- tools ------------------------------------------------------------------


@dataclass(frozen=True)
class ToolCallRequested(Event):
    call_id: str
    name: str
    arguments: dict


@dataclass(frozen=True)
class ToolCallFinished(Event):
    call_id: str
    name: str
    result: dict


# --- motion -----------------------------------------------------------------


@dataclass(frozen=True)
class MotionStarting(Event):
    task_id: str
    motion: str
    side: str


@dataclass(frozen=True)
class MotionAccepted(Event):
    task_id: str
    motion: str
    side: str


@dataclass(frozen=True)
class MotionRejected(Event):
    task_id: str
    motion: str
    side: str
    started_at: float
    reason: str
    message: str


@dataclass(frozen=True)
class MotionProgress(Event):
    task_id: str
    phase: str
    progress: float
    elapsed: float


@dataclass(frozen=True)
class MotionCompleted(Event):
    task_id: str


@dataclass(frozen=True)
class MotionFailed(Event):
    task_id: str
    reason: str
    message: str


@dataclass(frozen=True)
class MotionCanceled(Event):
    task_id: str


@dataclass(frozen=True)
class SafetyTriggered(Event):
    task_id: str
    message: str


# --- robot ------------------------------------------------------------------


@dataclass(frozen=True)
class DriveStatus(Event):
    request_id: str
    left: str = "unknown"
    right: str = "unknown"
    enable: bool | None = None
    status: str = "idle"
    matched: tuple[str, ...] = ()
    feedback_only: bool = False


@dataclass(frozen=True)
class RobotStateChanged(Event):
    state: str  # "idle" | "executing" | "stopping" | "offline"
    motion: str


# --- perception, memory, people ---------------------------------------------


@dataclass(frozen=True)
class CameraCaptured(Event):
    """The JPEG is served at /camera/<capture_id>.jpg while it is in CaptureLog."""

    capture_id: str
    note: str
    source: str = "rgb"


@dataclass(frozen=True)
class MemoryChanged(Event):
    action: str  # "added" | "removed"
    fact_id: str
    text: str


@dataclass(frozen=True)
class CaregiverCalled(Event):
    call_id: str
    reason: str
    urgency: str  # "normal" | "urgent"
    delivered: bool  # the notification service confirmed delivery
    message: str  # delivery error when not delivered


@dataclass(frozen=True)
class CaregiverAcknowledged(Event):
    call_id: str


def to_json(event: Event) -> dict:
    return {"kind": type(event).__name__, **asdict(event)}

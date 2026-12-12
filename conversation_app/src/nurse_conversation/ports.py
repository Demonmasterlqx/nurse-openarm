"""Boundary between the core and the outside world.

The core (handler, task manager, tools, profile, event bus) depends only on the
protocols in this file:

    ConversationBackend  -> Qwen, DeepSeek/Tencent, text APIs or scripted commands
    MotionPort           -> local care/dance player or /openarm/execute_skill
    RobotStatePort       -> joint feedback, local care playback and skill state
    CameraPort           -> three ROS camera views
    FacePort             -> ROS face expression service
    MemoryPort           -> JSON file on disk
    CaregiverPort        -> HTTP webhook

Adapters live in backends/, audio/, robot/, memory/ and caregiver/.
Nothing in the core imports an adapter module; main.py is the only place that
wires them together.
"""

from collections.abc import AsyncIterator, Awaitable, Callable
from dataclasses import dataclass
from typing import Protocol

from .events import Event

SAMPLE_RATE = 24_000
FRAME_SAMPLES = 480
FRAME_BYTES = FRAME_SAMPLES * 2
INPUT_BUFFER_SECONDS = 0.5


# --- conversation backend -----------------------------------------------------


@dataclass(frozen=True)
class SessionConfig:
    instructions: str  # Profile prompt body followed by remembered facts
    tools: list[dict]  # function schemas from ToolRegistry.schemas()
    voice: str
    greeting: str
    audio: bool  # False in --text mode


@dataclass(frozen=True)
class Transcript:
    role: str  # "user" | "assistant"
    item_id: str
    text: str
    final: bool
    replace: bool = False


@dataclass(frozen=True)
class ToolCall:
    call_id: str
    name: str
    arguments: dict
    current: Callable[[], bool] | None = None


@dataclass(frozen=True)
class SpeechStarted:
    """A microphone turn was opened for recognition."""

    item_id: str | None = None


@dataclass(frozen=True)
class InputDiscarded:
    """Internal ASR notification for an empty, failed or dropped microphone turn."""

    item_id: str


@dataclass(frozen=True)
class ResponseDone:
    """The assistant finished one model response."""


@dataclass(frozen=True)
class BackendError:
    message: str
    fatal: bool = False


BackendEvent = Transcript | ToolCall | SpeechStarted | ResponseDone | BackendError | Event


class ConversationBackend(Protocol):
    async def connect(self, session: SessionConfig) -> None: ...

    async def send_text(self, text: str) -> None:
        """A complete user turn typed instead of spoken; triggers a response."""

    def events(self) -> AsyncIterator[BackendEvent]: ...

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        """Return a tool result and let the model continue its response."""

    async def inject(self, text: str, respond: bool) -> None:
        """Add a system-side message (e.g. a motion outcome) to the context.

        respond=True asks the model to reply now; respond=False only
        records it so later turns can see it.
        """

    async def attach_image(self, jpeg: bytes, note: str) -> str | None:
        """Queue a native image after the tool result, or return a visual observation
        for the tool result when the conversational model only accepts text/audio.
        """

    async def interrupt(self) -> None:
        """Cancel the response in progress and truncate unplayed assistant audio."""

    async def close(self) -> None: ...


AttachImage = Callable[[bytes, str], Awaitable[str | None]]


# --- audio ----------------------------------------------------------------------


class SpeechUnavailable(Exception):
    """Speech synthesis could not produce the requested audio."""


class AudioIO(Protocol):
    def start(self) -> None: ...

    def frames(self) -> AsyncIterator[bytes | None]:
        """Microphone frames. None marks a discarded input turn."""

    async def play(self, pcm: bytes) -> None:
        """Queue assistant audio for playback; returns without waiting."""

    def clear(self) -> None:
        """Drop all queued, not yet played assistant audio."""

    @property
    def playing(self) -> bool: ...

    async def close(self) -> None: ...


# --- robot ----------------------------------------------------------------------

# Mirrors ExecuteSkill.Result error codes.
SKILL_ERRORS = {
    0: "ok",
    1: "busy",
    3: "invalid_goal",
    4: "planning_failed",
    5: "controller_failed",
    6: "canceled",
    7: "timeout",
}

CARE_MOTIONS = ("wave", "salute", "hug")
SKILLS = ("pose_home", "pose_hands_up")
TAIJI_NUMBER = "02"
DANCES = {
    "01": "开门迎客", TAIJI_NUMBER: "太极云手", "03": "彩蝶双飞", "04": "轻舟摇桨", "05": "秧歌摆袖",
    "06": "小小指挥家", "07": "湖面起浪", "08": "欢乐对鼓", "09": "月下圆舞", "10": "花开送福",
    "all": "十支舞顺序连演",
}


@dataclass(frozen=True)
class MotionGoal:
    motion: str  # a name from CARE_MOTIONS, SKILLS or dance_<id>
    side: str  # "left" | "right" | "" for care motions; "left" | "right" | "both" for skills
    speed_scale: float
    request_id: str


@dataclass(frozen=True)
class MotionFeedback:
    phase: str  # "entering" | "executing" | "stopping"
    progress: float  # 0..1
    elapsed: float


@dataclass(frozen=True)
class MotionResult:
    success: bool
    error: str
    message: str


class MotionUnconfirmed(Exception):
    """The action server could not confirm execution or stopping."""


class MotionRequestNotSent(MotionUnconfirmed):
    """The middleware failed to send the request."""


class MotionRefused(Exception):
    """The action server explicitly refused the request."""


class MotionHandle(Protocol):
    async def started(self) -> MotionResult | None:
        """Wait until the motion starts (None) or ends before starting (its result)."""

    async def result(self) -> MotionResult: ...

    async def cancel(self) -> None:
        """Request cancellation. Only the terminal result confirms stopping.

        MotionRefused and MotionUnconfirmed distinguish a refusal from loss of the reply.
        """


class MotionPort(Protocol):
    async def submit(
        self, goal: MotionGoal, on_feedback: Callable[[MotionFeedback], None]
    ) -> MotionHandle:
        """Send a goal. on_feedback is invoked on the event loop thread."""


@dataclass(frozen=True)
class RobotState:
    state: str  # "idle" | "executing" | "stopping" | "offline"
    motion: str
    request_id: str
    progress: float


class RobotStatePort(Protocol):
    def latest(self) -> RobotState: ...

    def on_change(self, callback: Callable[[RobotState], None]) -> None:
        """callback is invoked on the event loop thread."""


class FacePort(Protocol):
    async def set_expression(self, expression: str) -> dict: ...


Inject = Callable[[str, bool], Awaitable[None]]


# --- perception, memory, people -------------------------------------------------


class CameraUnavailable(Exception):
    """The camera device is missing or held by another process (e.g. VR teleop)."""


class CameraPort(Protocol):
    async def capture_jpeg(self, source: str = "rgb") -> bytes:
        """One fresh RGB, thermal or annotated frame as JPEG. Raises CameraUnavailable."""


@dataclass(frozen=True)
class SensorFrame:
    data: bytes
    stamp_ns: int
    received_ns: int
    width: int = 0  # Only raw thermal frames need dimensions on the wire.
    height: int = 0


@dataclass(frozen=True)
class MemoryFact:
    fact_id: str
    text: str
    created_at: float


class MemoryPort(Protocol):
    def facts(self) -> list[MemoryFact]:
        """All facts, oldest first."""

    def add(self, text: str) -> MemoryFact: ...

    def remove(self, fact_id: str) -> bool:
        """False when no fact has that id."""


@dataclass(frozen=True)
class CaregiverCall:
    call_id: str
    reason: str
    urgency: str  # "normal" | "urgent"
    created_at: float


class CaregiverUnreachable(Exception):
    """The notification service did not confirm delivery."""


class CaregiverPort(Protocol):
    async def notify(self, call: CaregiverCall) -> None:
        """Deliver the call to the people on duty. Raises CaregiverUnreachable."""

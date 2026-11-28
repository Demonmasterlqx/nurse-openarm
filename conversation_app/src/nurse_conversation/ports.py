"""Boundary between the core and the outside world.

The core (handler, task manager, tools, profile, event bus) depends only on the
protocols in this file. Each protocol has exactly one kind of coupling behind it:

    ConversationBackend  -> network (Realtime WebSocket / chat completions /
                            ASR-LLM-TTS services)
    AudioIO              -> sound card
    MotionPort           -> ROS 2 action /openarm/execute_care_motion
    RobotStatePort       -> ROS 2 topic  /openarm/motion_manager/state
    CameraPort           -> V4L2 device through ffmpeg
    MemoryPort           -> JSON file on disk
    CaregiverPort        -> HTTP webhook

Adapters live in backends/, audio/, robot/, camera/, memory/ and caregiver/.
Nothing in the core imports an adapter module; main.py is the only place that
wires them together.

Audio format everywhere inside the app: PCM16 little-endian, mono, 24 kHz,
20 ms frames (960 bytes). Adapters resample at their own boundary.
"""

from collections.abc import AsyncIterator, Awaitable, Callable
from dataclasses import dataclass
from typing import Protocol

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
    audio: bool  # False in --text mode: backends must not produce AudioOut


@dataclass(frozen=True)
class AudioOut:
    pcm: bytes


@dataclass(frozen=True)
class Transcript:
    role: str  # "user" | "assistant"
    item_id: str
    text: str
    final: bool


@dataclass(frozen=True)
class ToolCall:
    call_id: str
    name: str
    arguments: dict


@dataclass(frozen=True)
class SpeechStarted:
    """Server-side VAD detected the user. Local VAD is usually earlier."""

    item_id: str | None = None


@dataclass(frozen=True)
class ResponseDone:
    """The assistant finished one response (all audio has been sent)."""


@dataclass(frozen=True)
class BackendError:
    message: str
    fatal: bool = False


BackendEvent = AudioOut | Transcript | ToolCall | SpeechStarted | ResponseDone | BackendError


class ConversationBackend(Protocol):
    async def connect(self, session: SessionConfig) -> None: ...

    async def send_audio(self, pcm: bytes) -> None: ...

    async def clear_input(self) -> None:
        """Discard the unfinished microphone turn after an input gap."""

    async def send_text(self, text: str) -> None:
        """A complete user turn typed instead of spoken; triggers a response."""

    def events(self) -> AsyncIterator[BackendEvent]: ...

    async def send_tool_result(self, call_id: str, result: dict) -> None:
        """Return a tool result and let the model continue its response."""

    async def inject(self, text: str, respond: bool) -> None:
        """Add a system-side message (e.g. a motion outcome) to the context.

        respond=True asks the model to speak about it now; respond=False only
        records it so later turns can see it.
        """

    async def attach_image(self, jpeg: bytes, note: str) -> None:
        """Make a camera frame visible to the model for its next response.

        Called from inside a tool before the tool returns. The backend places
        the image after that tool's result in the conversation (chat APIs
        forbid anything between an assistant tool call and its tool message),
        so the continuation that follows the tool result can see it. `note`
        travels with the image as text, e.g. what the user asked to look at.
        """

    async def user_speech(self, active: bool) -> None:
        """Local VAD edge from the microphone (True: the user started talking).

        The handler forwards every UserSpeechStarted / UserSpeechEnded. Backends
        with their own turn detection (Realtime server VAD, chat text turns)
        ignore it. PipelineBackend uses it to decide when a user turn is over,
        because FunASR may split one sentence into several offline results.
        """

    async def interrupt(self) -> None:
        """Cancel the response in progress and truncate unplayed assistant audio."""

    async def close(self) -> None: ...


AttachImage = Callable[[bytes, str], Awaitable[None]]


# --- audio ----------------------------------------------------------------------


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

# Mirrors ExecuteCareMotion.Result error codes.
MOTION_ERRORS = {
    0: "ok",
    1: "busy",
    2: "not_owner",
    3: "invalid_goal",
    4: "safety_check_failed",
    5: "controller_failed",
    6: "canceled",
    7: "timeout",
}

# Mirrors ExecuteSkill.Result error codes (/openarm/execute_skill, MoveIt-planned).
SKILL_ERRORS = {**MOTION_ERRORS, 4: "planning_failed"}

# Goals are routed by name: care motions to /openarm/execute_care_motion,
# skills to /openarm/execute_skill. Both servers share the MotionPort contract.
CARE_MOTIONS = ("wave", "salute", "hug", "handover")
SKILLS = ("pose_home", "pose_hands_up", "gripper_open", "gripper_close")


@dataclass(frozen=True)
class MotionGoal:
    motion: str  # a name from CARE_MOTIONS or SKILLS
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
    error: str  # value of MOTION_ERRORS
    message: str


class MotionUnconfirmed(Exception):
    """The action server could not confirm execution or stopping."""


class MotionRequestNotSent(MotionUnconfirmed):
    """The middleware failed to send the request."""


class MotionRefused(Exception):
    """The action server explicitly refused the request."""


class MotionHandle(Protocol):
    async def started(self) -> MotionResult | None:
        """Wait until the motion starts (None) or ends before starting (its result).

        Motion Manager accepts every well-formed goal at the ROS level and then
        aborts with an error code when it cannot run it, so a rejection arrives
        here as an early result.
        """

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
    control_owner: str
    progress: float


class RobotStatePort(Protocol):
    def latest(self) -> RobotState: ...

    def on_change(self, callback: Callable[[RobotState], None]) -> None:
        """callback is invoked on the event loop thread."""


Inject = Callable[[str, bool], Awaitable[None]]


# --- perception, memory, people -------------------------------------------------


class CameraUnavailable(Exception):
    """The camera device is missing or held by another process (e.g. VR teleop)."""


class CameraPort(Protocol):
    async def capture_jpeg(self) -> bytes:
        """One color frame as JPEG. Raises CameraUnavailable."""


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

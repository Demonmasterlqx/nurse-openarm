"""Tool base class and the services a tool may use."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import TYPE_CHECKING, ClassVar

from ..captures import CaptureLog
from ..event_bus import EventBus
from ..ports import AttachImage, CameraPort, FacePort, MemoryPort, RobotStatePort

if TYPE_CHECKING:
    from ..assistance import AssistanceDesk
    from ..task_manager import TaskManager
    from ..speech import SpeechPlayback


@dataclass
class ToolContext:
    """Services a tool may use. A tool never reaches an adapter any other way."""

    tasks: "TaskManager"
    state: RobotStatePort
    bus: EventBus
    camera: CameraPort | None
    captures: CaptureLog
    attach_image: AttachImage  # bound to the backend's attach_image
    memory: MemoryPort
    assistance: "AssistanceDesk | None"  # None when CAREGIVER_WEBHOOK_URL is unset
    face: FacePort | None = None
    speech: "SpeechPlayback | None" = None


class Tool(ABC):
    """One function the model can call.

    Subclasses set the class attributes and implement __call__. The module file
    name must equal `name`. Tools never talk to ROS directly: motion goes
    through `ctx.tasks`, robot state through `ctx.state`.
    """

    name: ClassVar[str]
    description: ClassVar[str]
    parameters_schema: ClassVar[dict]

    @abstractmethod
    async def __call__(self, ctx: ToolContext, **kwargs) -> dict: ...

    def schema(self) -> dict:
        return {
            "type": "function",
            "name": self.name,
            "description": self.description,
            "parameters": self.parameters_schema,
        }


NO_ARGS = {"type": "object", "properties": {}, "additionalProperties": False}

SIDE_ARG = {
    "type": "object",
    "properties": {"side": {"type": "string", "enum": ["left", "right"]}},
    "required": ["side"],
    "additionalProperties": False,
}

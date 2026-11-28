"""Tool base class and the services a tool may use."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import TYPE_CHECKING, ClassVar

from ..ports import CameraPort, RobotStatePort

if TYPE_CHECKING:
    from ..task_manager import TaskManager


@dataclass
class ToolContext:
    tasks: "TaskManager"
    state: RobotStatePort
    camera: CameraPort | None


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

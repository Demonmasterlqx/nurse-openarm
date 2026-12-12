from typing import ClassVar

from ..events import CameraCaptured
from ..ports import CameraUnavailable
from .core import Tool, ToolContext


class Camera(Tool):
    name = "camera"
    description = (
        "Take one picture with the head camera and look at it. Use when the user "
        "asks what you see or refers to something in front of you. Describe only "
        "what is visible; do not guess identities or medical conditions."
    )
    parameters_schema: ClassVar[dict] = {
        "type": "object",
        "properties": {
            "question": {
                "type": "string",
                "description": "What to look for in the picture, in the user's words.",
            }
        },
        "required": ["question"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, question: str) -> dict:
        try:
            jpeg = await ctx.camera.capture_jpeg()
            observation = await ctx.attach_image(jpeg, question)
        except CameraUnavailable as exc:
            return {"status": "unavailable", "message": str(exc)}
        capture_id = ctx.captures.put(jpeg)
        ctx.bus.publish(CameraCaptured(capture_id, question))
        result = {"status": "captured", "capture_id": capture_id}
        if observation:
            result["observation"] = observation
        return result

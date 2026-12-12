from typing import ClassVar

from ..events import CameraCaptured
from ..ports import CameraUnavailable
from .core import Tool, ToolContext


class Camera(Tool):
    name = "camera"
    description = (
        "按需观察一帧。rgb 为原彩色图，thermal 为带摄氏色阶的表面热像，faces 为彩色人脸框及面部最高温。"
        "多路对照时分别请求每一路。不得推断身份、核心体温或诊断。"
    )
    parameters_schema: ClassVar[dict] = {
        "type": "object",
        "properties": {
            "source": {"type": "string", "enum": ["rgb", "thermal", "faces"], "default": "rgb"},
            "question": {
                "type": "string",
                "description": "要观察的问题。",
            }
        },
        "required": ["question"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, question: str, source: str = "rgb") -> dict:
        try:
            jpeg = await ctx.camera.capture_jpeg(source)
            note = question
            if source == "thermal":
                note = "热像，底部为摄氏色阶，表示表面温度。" + question
            elif source == "faces":
                note = "彩色面部标注图，框上为面部最高表面温度（摄氏度）。" + question
            observation = await ctx.attach_image(jpeg, note)
        except CameraUnavailable as exc:
            return {"status": "unavailable", "source": source, "message": str(exc)}
        capture_id = ctx.captures.put(jpeg)
        ctx.bus.publish(CameraCaptured(capture_id, question, source))
        result = {"status": "captured", "source": source, "capture_id": capture_id}
        if observation:
            result["observation"] = observation
        return result

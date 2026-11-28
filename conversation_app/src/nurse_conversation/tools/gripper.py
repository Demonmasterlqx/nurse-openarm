from .core import Tool, ToolContext


class Gripper(Tool):
    name = "gripper"
    description = (
        "Open or close one or both grippers. Closing can pinch: only close when the "
        "user asks and nobody's fingers are between the gripper fingers. Returns as "
        "soon as the motion starts."
    )
    parameters_schema = {
        "type": "object",
        "properties": {
            "action": {"type": "string", "enum": ["open", "close"]},
            "side": {"type": "string", "enum": ["left", "right", "both"]},
        },
        "required": ["action", "side"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, action: str, side: str) -> dict:
        return await ctx.tasks.start_motion(f"gripper_{action}", side)

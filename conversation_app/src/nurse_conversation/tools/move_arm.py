from .core import Tool, ToolContext


class MoveArm(Tool):
    name = "move_arm"
    description = (
        "Move one or both arms to a named posture planned by MoveIt: 'home' (arms "
        "down at rest) or 'hands_up' (both hands raised). Returns as soon as "
        "planning starts; you will be told when it finishes. Only when nobody is "
        "within reach of the arms."
    )
    parameters_schema = {
        "type": "object",
        "properties": {
            "pose": {"type": "string", "enum": ["home", "hands_up"]},
            "side": {"type": "string", "enum": ["left", "right", "both"]},
        },
        "required": ["pose", "side"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, pose: str, side: str) -> dict:
        return await ctx.tasks.start_motion(f"pose_{pose}", side)

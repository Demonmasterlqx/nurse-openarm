from .core import Tool, ToolContext


class MoveArm(Tool):
    name = "move_arm"
    description = "在双臂范围无人时移动左臂、右臂或双臂到指定姿态。home 放下休息，hands_up 举手。开始规划时返回。"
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

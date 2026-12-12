from ..ports import DANCES, TAIJI_NUMBER
from .core import Tool, ToolContext


class Dance(Tool):
    name = "dance"
    description = (
        "按明确要求表演指定舞蹈。双臂范围必须无人且无障碍。仅在明确要求连演时用 all。"
        f"“给我打一套太极，配上音乐”只调用一次，选 {TAIJI_NUMBER}，动作自带同步配乐。"
        + "、".join(f"{number} {title}" for number, title in DANCES.items())
    )
    parameters_schema = {
        "type": "object",
        "properties": {"number": {"type": "string", "enum": list(DANCES)}},
        "required": ["number"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, number: str) -> dict:
        return await ctx.tasks.start_motion(f"dance_{number}", "")

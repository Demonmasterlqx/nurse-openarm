from ..ports import TAIJI_NUMBER
from .core import NO_ARGS, Tool, ToolContext


class PerformTaiji(Tool):
    name = "perform_taiji"
    description = (
        "仅应明确的太极表演请求，在双臂范围无人、无障碍时表演太极云手。"
        "一次调用同步完成双臂动作和原配音乐，不是说话手势。受理后另行通知结果。"
    )
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext) -> dict:
        return await ctx.tasks.start_motion(f"dance_{TAIJI_NUMBER}", "")

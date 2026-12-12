from .core import NO_ARGS, Tool, ToolContext


class CancelMotion(Tool):
    name = "cancel_motion"
    description = "要求停止或有危险时立即取消当前动作。只有 canceled 才确认已取消，未能确认停稳时如实说明。"
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.cancel_current(announce=False)

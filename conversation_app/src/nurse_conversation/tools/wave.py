from .core import NO_ARGS, Tool, ToolContext


class Wave(Tool):
    name = "wave"
    description = "双臂挥手，开始时返回，完成后另行通知。"
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.start_motion("wave", "")

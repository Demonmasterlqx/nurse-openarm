from .core import NO_ARGS, Tool, ToolContext


class Hug(Tool):
    name = "hug"
    description = "只在双臂范围内无人时隔空演示拥抱，禁止接触真人。"
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.start_motion("hug", "")

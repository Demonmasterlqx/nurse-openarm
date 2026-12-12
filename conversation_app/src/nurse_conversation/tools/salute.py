from .core import SIDE_ARG, Tool, ToolContext


class Salute(Tool):
    name = "salute"
    description = "用指定的一只手敬礼，开始时返回。"
    parameters_schema = SIDE_ARG

    async def __call__(self, ctx: ToolContext, side: str) -> dict:
        return await ctx.tasks.start_motion("salute", side)

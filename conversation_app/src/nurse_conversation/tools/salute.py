from .core import SIDE_ARG, Tool, ToolContext


class Salute(Tool):
    name = "salute"
    description = (
        "Salute with one hand. Returns as soon as the motion starts; you will be "
        "told when it finishes."
    )
    parameters_schema = SIDE_ARG

    async def __call__(self, ctx: ToolContext, side: str) -> dict:
        return await ctx.tasks.start_motion("salute", side)

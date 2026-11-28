from .core import NO_ARGS, Tool, ToolContext


class Hug(Tool):
    name = "hug"
    description = (
        "Perform the embrace gesture in free space. Only for demonstrations with "
        "nobody inside the arms' reach. Returns as soon as the motion starts."
    )
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.start_motion("hug", "")

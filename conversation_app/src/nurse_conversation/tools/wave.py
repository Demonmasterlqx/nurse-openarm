from .core import NO_ARGS, Tool, ToolContext


class Wave(Tool):
    name = "wave"
    description = (
        "Wave both arms to greet or say goodbye. Returns as soon as the motion "
        "starts; you will be told when it finishes. Keep talking meanwhile."
    )
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.start_motion("wave", "")

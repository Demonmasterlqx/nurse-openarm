from .core import NO_ARGS, Tool, ToolContext


class CancelMotion(Tool):
    name = "cancel_motion"
    description = (
        "Stop the running motion. Call immediately when the user asks the robot to "
        "stop or not to move. Only canceled confirms a controlled stop. Report an unconfirmed result to the user."
    )
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return await ctx.tasks.cancel_current(announce=False)

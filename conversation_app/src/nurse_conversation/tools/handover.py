from .core import SIDE_ARG, Tool, ToolContext


class Handover(Tool):
    name = "handover"
    description = (
        "Hand the held object to the user with one hand. The gripper opens on a "
        "fixed timer, so warn the user to hold the object. Returns as soon as the "
        "motion starts."
    )
    parameters_schema = SIDE_ARG

    async def __call__(self, ctx: ToolContext, side: str) -> dict:
        return await ctx.tasks.start_motion("handover", side)

from .core import SIDE_ARG, Tool, ToolContext


class Handover(Tool):
    name = "handover"
    description = (
        "Prepare a handover with one hand. Relay the timed-release warning and "
        "confirmation phrase to the user. The user must confirm before motion starts."
    )
    parameters_schema = SIDE_ARG

    async def __call__(self, ctx: ToolContext, side: str) -> dict:
        return ctx.tasks.prepare_handover(side)

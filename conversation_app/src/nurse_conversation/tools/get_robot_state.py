from dataclasses import asdict

from .core import NO_ARGS, Tool, ToolContext


class GetRobotState(Tool):
    name = "get_robot_state"
    description = "Get whether the arms are idle or moving, the current motion and who controls the arms."
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return asdict(ctx.state.latest())

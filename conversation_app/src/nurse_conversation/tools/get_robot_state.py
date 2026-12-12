from dataclasses import asdict

from .core import NO_ARGS, Tool, ToolContext


class GetRobotState(Tool):
    name = "get_robot_state"
    description = "查询双臂是否空闲、当前动作和控制方。"
    parameters_schema = NO_ARGS

    async def __call__(self, ctx: ToolContext, **kwargs) -> dict:
        return asdict(ctx.state.latest())

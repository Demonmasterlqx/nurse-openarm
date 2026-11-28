from .core import Tool, ToolContext


class GetTaskStatus(Tool):
    name = "get_task_status"
    description = "Get the phase and progress of a motion task. Omit task_id for the latest one."
    parameters_schema = {
        "type": "object",
        "properties": {"task_id": {"type": "string"}},
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, task_id: str = "") -> dict:
        return ctx.tasks.status(task_id)

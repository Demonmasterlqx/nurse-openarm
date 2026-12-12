from .core import Tool, ToolContext


class GetTaskStatus(Tool):
    name = "get_task_status"
    description = "查询动作阶段、进度和结果，省略 task_id 时查询最近一次。"
    parameters_schema = {
        "type": "object",
        "properties": {"task_id": {"type": "string"}},
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, task_id: str = "") -> dict:
        return ctx.tasks.status(task_id)

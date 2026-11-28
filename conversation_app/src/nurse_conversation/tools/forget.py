from ..events import MemoryChanged
from .core import Tool, ToolContext


class Forget(Tool):
    name = "forget"
    description = (
        "Delete a remembered fact when the user asks you to forget it. The ids are "
        "listed with the facts in your instructions."
    )
    parameters_schema = {
        "type": "object",
        "properties": {"fact_id": {"type": "string"}},
        "required": ["fact_id"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, fact_id: str) -> dict:
        if not ctx.memory.remove(fact_id):
            return {"status": "unknown_fact"}
        ctx.bus.publish(MemoryChanged("removed", fact_id, ""))
        return {"status": "forgotten"}

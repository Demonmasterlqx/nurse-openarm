from ..events import MemoryChanged
from .core import Tool, ToolContext


class Remember(Tool):
    name = "remember"
    description = (
        "Save one short fact the user wants you to keep across conversations, such "
        "as their name or a preference. Only when the user asks you to remember it. "
        "Never store diagnoses, medication or other health details."
    )
    parameters_schema = {
        "type": "object",
        "properties": {"fact": {"type": "string", "minLength": 1, "maxLength": 200}},
        "required": ["fact"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, fact: str) -> dict:
        saved = ctx.memory.add(fact)
        ctx.bus.publish(MemoryChanged("added", saved.fact_id, saved.text))
        return {"status": "remembered", "fact_id": saved.fact_id}

from ..events import MemoryChanged
from .core import Tool, ToolContext


class Remember(Tool):
    name = "remember"
    description = "仅按用户要求保存一条简短的普通偏好或称呼，不记录诊断、用药或其他健康隐私。"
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

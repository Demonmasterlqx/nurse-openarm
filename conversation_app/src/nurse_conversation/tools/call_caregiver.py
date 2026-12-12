from .core import Tool, ToolContext


class CallCaregiver(Tool):
    name = "call_caregiver"
    description = "按需请护理人员到场，跌倒、呼吸困难、胸痛或出血等情况选 urgent。如实告知是否送达。"
    parameters_schema = {
        "type": "object",
        "properties": {
            "reason": {"type": "string", "minLength": 1, "maxLength": 200},
            "urgency": {"type": "string", "enum": ["normal", "urgent"]},
        },
        "required": ["reason", "urgency"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, reason: str, urgency: str) -> dict:
        return await ctx.assistance.call(reason, urgency)

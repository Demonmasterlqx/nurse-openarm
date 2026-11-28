from .core import Tool, ToolContext


class CallCaregiver(Tool):
    name = "call_caregiver"
    description = (
        "Ask a nurse or caregiver to come. Use when the user asks for a person, "
        "reports pain, a fall, breathing trouble or anything you cannot help with. "
        "Use urgency 'urgent' for falls, breathing trouble, chest pain or bleeding. "
        "Tell the user whether the call was delivered."
    )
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

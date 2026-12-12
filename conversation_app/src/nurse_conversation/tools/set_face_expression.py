from .core import Tool, ToolContext


class SetFaceExpression(Tool):
    name = "set_face_expression"
    description = "设置持续显示的表情。eyes 待机张望，serious 认真，smile 微笑，wink 眨眼，think 沉思。"
    parameters_schema = {
        "type": "object",
        "properties": {
            "expression": {
                "type": "string",
                "enum": ["eyes", "serious", "smile", "wink", "think"],
            }
        },
        "required": ["expression"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, expression: str) -> dict:
        if ctx.face is None:
            return {
                "success": False,
                "status": "unavailable",
                "message": "face client is not configured",
                "expression": expression,
            }
        return await ctx.face.set_expression(expression)

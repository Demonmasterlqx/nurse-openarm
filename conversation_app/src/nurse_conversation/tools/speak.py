import re

from .core import Tool, ToolContext


class Speak(Tool):
    name = "speak"
    description = "将自然话语说给用户听。只传要说的话，不重复已播内容。被打断后先听用户说完。"
    parameters_schema = {
        "type": "object",
        "properties": {
            "text": {"type": "string", "pattern": r"\S", "description": "要说的话。"},
            "language": {"type": "string", "enum": ["zh-CN", "en", "yue"],
                         "description": "普通话、英语或粤语。"},
            "volume": {"type": "number", "minimum": -10, "maximum": 10, "default": 0,
                       "description": "0 为正常音量，负值减小，正值增大。"},
            "voice": {"type": "string", "enum": ["female", "male"], "default": "female"},
        },
        "required": ["text", "language"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, text: str, language: str, volume=0, voice="female"):
        if re.search(
            r"</?(?:think|reasoning|tool_call|function)\b|reasoning_content|tool_calls?\b|DSML|"
            r"(?:wave|salute|hug|speak|dance|perform_taiji|camera|remember|forget)\s*\(|"
            r'"(?:arguments|function|name)"\s*:|set_face_expression|cancel_motion|get_task_status|'
            r"get_robot_state|move_arm|call_caregiver|调用(?:了)?(?:工具|函数|接口|API)|function call|"
            r"^\s*(?:[（(【\[].*[）)】\]]|\*.*\*|保持沉默|沉默|不回应)\s*$",
            text, re.I,
        ):
            return {"error": "请只说自然话语，省略内部信息。"}
        return await ctx.speech.speak(text, language, volume, voice)

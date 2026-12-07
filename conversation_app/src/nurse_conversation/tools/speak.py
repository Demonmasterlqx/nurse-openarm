from .core import Tool, ToolContext


class Speak(Tool):
    name = "speak"
    description = (
        "Say the given words aloud. Use for audible replies, greetings and spoken updates. "
        "Plain assistant text is displayed silently. Write text in the requested language, "
        "otherwise match the user, defaulting to Mandarin. Choose volume and voice for "
        "this utterance. After playback, do not repeat it. If interrupted, listen to the user."
    )
    parameters_schema = {
        "type": "object",
        "properties": {
            "text": {"type": "string", "pattern": r"\S", "description": "Exact words to say."},
            "language": {"type": "string", "enum": ["zh-CN", "en", "yue"],
                         "description": "Mandarin, English or Cantonese."},
            "volume": {"type": "number", "minimum": -10, "maximum": 10, "default": 0,
                       "description": "0 is normal. Negative is quieter, positive is louder."},
            "voice": {"type": "string", "enum": ["female", "male"], "default": "female"},
        },
        "required": ["text", "language"],
        "additionalProperties": False,
    }

    async def __call__(self, ctx: ToolContext, text: str, language: str, volume=0, voice="female"):
        return await ctx.speech.speak(text, language, volume, voice)

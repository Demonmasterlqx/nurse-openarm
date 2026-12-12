"""Whole-turn command matching shared by voice backends."""

import re

from ..ports import DANCES, TAIJI_NUMBER


def command_text(text: str) -> str:
    text = text.lower().strip(" \n。！!？?.,，")
    text = re.sub(
        r"^(?:(?:嗯|护理助手|护士|机器人|你好|您好|麻烦你|能不能|能否|可以|请你|请|你|帮我|给我|我想看你|我想让你)[，,\s]*)+",
        "",
        text,
    )
    return re.sub(r"^please\s+", "", text).rstrip("吧好吗呢")


def requested_dance(text: str) -> str | None:
    if re.fullmatch(
        r"(?:能)?(?:打|来|表演|演示|展示|跳)(?:一?[套段]|一下)?太[极極](?:拳|[云雲]手)?"
        r"(?:[，,\s]*(?:配上?|加上?|带上?|放点)(?:背景)?音乐)?"
        r"|(?:perform|show me|do) tai ?chi(?: with music)?",
        text,
    ):
        return TAIJI_NUMBER
    for number, title in DANCES.items():
        if text in {f"跳{title}", f"表演{title}", f"跳舞{number}", f"dance {number}"}:
            return number
    if text in {"跳全部舞蹈", "顺序连演十支舞", "表演全部舞蹈", "dance all"}:
        return "all"
    return None

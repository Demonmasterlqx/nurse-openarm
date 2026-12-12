"""Sanitize public text and structured tool data, never provider envelopes."""

import math
import re

HIDDEN = "[redacted]"
SECRET = r"(?:auth(?:orization)?|bearer|cookie|password|passwd|credential|secret|token|signature|api[-_ ]?key|access[-_ ]?key|private[-_ ]?key)"
PRIVATE_KEY = re.compile(
    SECRET + r"|reasoning|thinking|chain.of.thought|headers?|provider.?response|raw.?response|dump|"
    r"audio|video|image|photo|pcm|media|base64|jpeg|jpg|png|bytes|blob|binary|url|payload|pixels|frames|"
    r"^(?:raw|data|body|analysis|choices|messages|response|request_body)$",
    re.I,
)
PRIVATE_TEXT = re.compile(
    r"<(think(?:ing)?|reasoning|analysis|tool_call|function)\b.*?(?:</\1\s*>|$)|"
    r"<\|channel\|>analysis.*?(?=<\|channel\|>final|$)|\[think\].*?(?:\[/think\]|$)|"
    r"\b(?:reasoning_content|chain_of_thought)\b.*|"
    r"(?:<\|begin_of_thought\|>|<\|im_start\|>analysis).*?(?:<\|end_of_thought\|>|<\|im_end\|>|$)|"
    r"(?:https?|wss?)://[^\s\"'<>]+|data:[^\s,]*,[^\s\"'<>]+|"
    r"(?:authorization|cookie|x-api-key|x-auth-token)[\"']?\s*:\s*[^\r\n]+|"
    r"(?:bearer|basic)\s+[-+\w./=]+|(?:sk-|AKID)[a-z0-9_-]{6,}|"
    r"(?:gh[pousr]_|github_pat_|xox[baprs]-|AKIA|ASIA)[a-z0-9_-]{10,}|"
    r"eyJ[\w-]+\.[\w-]+\.[\w-]+|"
    r"\b[\w-]*" + SECRET + r"[\w-]*[\"']?\s*(?:[:=：]|\bis\b)\s*(?:\"[^\"]*\"|'[^']*'|\S+)|"
    r"(?:/9j/|iVBORw0KGgo|UklGR|SUQz|OggS)[a-z0-9+/=_-]+|[a-z0-9+/_-]{128,}={0,2}",
    re.I | re.S | re.ASCII,
)


def secrets(config):
    values = (
        config.chat_api_key, config.realtime_api_key, config.caregiver_webhook_token,
        config.tencent_secret_id, config.tencent_secret_key,
        config.qwen and config.qwen.key, config.vision_workspace and config.vision_workspace[1],
    )
    return sorted({value for value in values if value}, key=len, reverse=True)


def public_text(value, credentials):
    for secret in credentials:
        if len(secret) >= 6:
            value = value.replace(secret, HIDDEN)
        else:
            value = re.sub(r"(?<![a-zA-Z0-9_])" + re.escape(secret) + r"(?![a-zA-Z0-9_])", HIDDEN, value)
    if re.search(r'''["'][\w.-]*(?:headers?|image|audio|payload|base64|provider_response|reasoning_content|choices|analysis)[\w.-]*["']\s*:''', value, re.I):
        return HIDDEN
    value = PRIVATE_TEXT.sub(HIDDEN, value)
    return re.sub(r"^.*?</(?:think|analysis|reasoning)\s*>", HIDDEN, value, flags=re.I | re.S)


def clean(value, credentials):
    if isinstance(value, str):
        return public_text(value, credentials)
    if isinstance(value, dict):
        return {
            public_text(key, credentials): clean(item, credentials)
            for key, item in value.items()
            if isinstance(key, str) and not PRIVATE_KEY.search(key)
        }
    if isinstance(value, (tuple, list)):
        return [clean(item, credentials) for item in value]
    if value is None or isinstance(value, (bool, int)) or isinstance(value, float) and math.isfinite(value):
        return value
    return HIDDEN


def diagnostic(message):
    if message.startswith(("Qwen ", "Chat HTTP ", "Chat request failed (", "Tencent ASR: ",
                           "malformed chunk:", "incomplete chat ", "missing speech call",
                           "Invalid or excessive Qwen PCM", "麦克风")):
        return message
    return "provider error" if message else ""

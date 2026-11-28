"""ASR + LLM + TTS as three services.  Coupling: network.  Stage 3+.

Planned services: FunASR (streaming ASR), an OpenAI-compatible
chat-completions endpoint with tool calling (Qwen), CosyVoice (streaming TTS).
Turn detection comes from local VAD events, so this backend needs the
UserSpeechEnded signal: the handler forwards audio, and this class buffers it
until ASR returns a final transcript.

Not part of the first implementation round; keep the stub raising until
RealtimeBackend and ScriptedBackend are done.
"""


class PipelineBackend:
    def __init__(self, asr_url: str, llm_url: str, tts_url: str) -> None:
        raise NotImplementedError

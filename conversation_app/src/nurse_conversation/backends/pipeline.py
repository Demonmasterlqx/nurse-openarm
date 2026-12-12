"""Streaming microphone recognition feeding the shared chat session."""

from __future__ import annotations

import asyncio
from dataclasses import replace
import json
from typing import TYPE_CHECKING

from .. import dialogue_log
from ..pcm import samples_16khz
from ..ports import CARE_MOTIONS, CameraUnavailable, InputDiscarded, SessionConfig, ToolCall, Transcript
from ..speech import SpeechPlayback
from .chat import ChatSession, ChatTurns

if TYPE_CHECKING:
    from .tencent_asr import TencentAsrStream


class PipelineBackend(ChatTurns):
    def __init__(self, asr: TencentAsrStream | None, chat: ChatSession) -> None:
        super().__init__(chat)
        self.asr = asr
        self.native_images = False
        self.gate = None
        self.turn = 0
        self.can_move = False
        self.issued = {}
        self.pending_results = {}
        self.observations = set()

    def bind_playback(self, speech: SpeechPlayback, wake_words: list[str], mode: str):
        from ..interruption import WakeGate

        self.gate = WakeGate(speech, wake_words, mode, self.chat.classify_interruption, self._on_asr)

    def _new_turn(self, user):
        self.turn += 1
        self.can_move = user
        self.issued.clear()
        self.chat.round_interrupted = True
        for request in self.observations:
            request.cancel()
        if self.gate:
            self.gate.speech.interrupt()
        if self.active:
            self.active.cancel()

    def _submit_text(self, text):
        self._new_turn(True)
        super()._submit_text(text)

    async def interrupt(self):
        self._new_turn(False)
        self.chat.round_interrupted = True
        self.chat.reply_wanted.clear()
        await super().interrupt()

    def _emit(self, event):
        if not isinstance(event, ToolCall):
            super()._emit(event)
            return
        turn = self.turn
        physical = event.name in (*CARE_MOTIONS, "dance", "perform_taiji", "move_arm")
        if physical or event.name in {"set_face_expression", "speak"}:
            key = (event.name, "" if event.name == "speak" else json.dumps(event.arguments, sort_keys=True))
            if key in self.issued:
                # Every wire call needs its own result, even when the effect runs once.
                self.issued[key].add_done_callback(
                    lambda done: self.chat.add_tool_result(event.call_id, done.result())
                )
                return
            if physical:
                if not self.can_move:
                    self.chat.add_tool_result(event.call_id, {
                        "status": "rejected", "reason": "需要新的明确动作请求",
                    })
                    return
                self.can_move = False
            result = asyncio.get_running_loop().create_future()
            self.issued[key] = self.pending_results[event.call_id] = result
        super()._emit(replace(event, current=lambda: self.turn == turn))

    async def send_tool_result(self, call_id: str, result: dict):
        if pending := self.pending_results.pop(call_id, None):
            pending.set_result(result)
            if "error" in result and self.issued.get(("speak", "")) is pending:
                del self.issued["speak", ""]
        await super().send_tool_result(call_id, result)

    async def attach_image(self, jpeg, note):
        request = asyncio.create_task(super().attach_image(jpeg, note))
        self.observations.add(request)
        try:
            return await request
        except asyncio.CancelledError:
            if asyncio.current_task().cancelling():
                raise
            raise CameraUnavailable("观察已中断") from None
        finally:
            self.observations.discard(request)

    async def inject(self, text, respond):
        if respond:
            self.can_move = False
            self.issued.clear()
            self.chat.repair = False
            self.chat.unspoken = False
            if self.chat.speech_tool:
                text = f"请现在用一次 speak 向用户传达以下问候或通知：{text}"
        await super().inject(text, respond)

    def _on_asr(self, event):
        if isinstance(event, InputDiscarded):
            return
        self.queue.put_nowait(event)
        if isinstance(event, Transcript) and event.final:
            dialogue_log.input_turn(event.item_id)
            self._submit_text(event.text)

    async def connect(self, session: SessionConfig) -> None:
        if self.asr:
            await self.asr.open(self.gate.observe if self.gate else self._on_asr)
        await super().connect(session)

    async def user_speech(self, active: bool) -> None:
        await self.asr.user_speech(active)

    async def send_audio(self, pcm: bytes) -> None:
        await self.asr.send(samples_16khz(pcm).round().astype("<i2").tobytes())

    async def clear_input(self) -> None:
        if self.gate:
            await self.gate.clear()
        await self.asr.end_segment()

    async def close(self) -> None:
        if self.gate:
            await self.gate.clear()
        if self.asr:
            await self.asr.close()
        await super().close()

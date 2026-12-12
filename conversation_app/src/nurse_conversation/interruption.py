"""Admit microphone turns that were captured while a speech tool was playing."""

import asyncio
import logging
import re
import unicodedata
from dataclasses import dataclass
from time import monotonic

from opencc import OpenCC

from . import dialogue_log
from .ports import InputDiscarded, SpeechStarted, Transcript
from .speech import SpeechPlayback, Utterance

LOG = logging.getLogger(__name__)
INTENT_TIMEOUT = 2.0
GREETING = re.compile(r"(?:(?:hey|hi|hello|excuse me)\b|喂|你好|您好|唔该|请问)?")
REQUEST = re.compile(
    r"(?:请(?:你|您|帮|等|停|说|问)|麻烦你|麻烦您|等一下|停一下|先停|"
    r"你可以|你能不能|你能帮|我想|我需要|唔该|等阵|停一停|可唔可以|"
    r"(?:can you|could you|would you|please|help me|wait|stop|i need)\b)"
)

_SIMPLIFIED = OpenCC("t2s")


def _normalize(text):
    text = _SIMPLIFIED.convert(unicodedata.normalize("NFKC", text).casefold())
    return " ".join("".join(c if c.isalnum() else " " for c in text).split())


def _alias_pattern(alias):
    word = re.escape(alias).replace(r"\ ", r"\s+")
    if alias[0].isascii():
        word = r"(?<![a-z0-9])" + word
    if alias[-1].isascii():
        word += r"(?![a-z0-9])"
    return word


@dataclass
class _Candidate:
    playback: Utterance
    echo: str
    stopped: bool = False
    final: Transcript | None = None
    task: asyncio.Task | None = None


class WakeGate:
    def __init__(self, speech: SpeechPlayback, wake_words, mode, classify, forward):
        self.speech, self.mode, self.classify = speech, mode, classify
        self.forward = forward
        self.aliases = sorted({_normalize(word) for word in wake_words}, key=lambda w: (-len(w), w))
        self.name = re.compile("|".join(_alias_pattern(word) for word in self.aliases))
        self.turns: dict[str, _Candidate | None] = {}  # None marks an idle start.
        self.workers = set()
        self.latest_id = None

    def _stop(self, turn, event, source):
        if self.latest_id == event.item_id and self.speech.current is turn.playback:
            turn.stopped = self.speech.interrupt()
            LOG.info("wake_stop turn=%s source=%s final=%s", event.item_id, source, event.final)

    def _rule(self, turn, event):
        text = _normalize(event.text)
        match = self.name.search(text)
        if text.replace(" ", "") in turn.echo:
            return "ignore"
        if text in {"停", "停下", "停一下", "停止动作", "停止手臂动作", "取消动作", "停一停", "stop", "stop moving"}:
            return "request"
        if not match:
            return "ignore"
        prefix, tail = text[: match.start()].strip(), text[match.end() :].strip()
        if GREETING.fullmatch(prefix):
            if not tail:
                return "call" if event.final else "wait"
            if REQUEST.match(tail):
                return "request"
        return "ambiguous"

    def observe(self, event):
        if isinstance(event, InputDiscarded):
            self._discard(event.item_id)
        elif isinstance(event, SpeechStarted):
            self.latest_id = event.item_id
            playback = self.speech.current
            self.turns[event.item_id] = (
                _Candidate(playback, _normalize(playback.text).replace(" ", ""))
                if playback
                else None
            )
            self.forward(event)
        elif not isinstance(event, Transcript):
            self.forward(event)
        elif event.item_id in self.turns:
            turn = self.turns[event.item_id]
            if turn is None:
                self.forward(event)
                if event.final:
                    self._discard(event.item_id)
            elif turn.final is None:
                self._overlap(turn, event)

    def _overlap(self, turn, event):
        rule = self._rule(turn, event)
        if rule in {"request", "call"}:
            self._stop(turn, event, "rule")
        if not event.final:
            return
        # Re-evaluate the final even after an early stop. ASR may have rewritten the name.
        turn.final = event
        if (
            rule == "ambiguous"
            and self.mode != "rules"
            and (turn.stopped or self.speech.current is turn.playback)
        ):
            turn.task = asyncio.create_task(self._judge(turn))
            self.workers.add(turn.task)
            turn.task.add_done_callback(self.workers.discard)
            return
        if rule == "request" and turn.stopped:
            self.forward(event)
        self._discard(event.item_id)

    async def _judge(self, turn):
        event = turn.final
        started = monotonic()
        try:
            async with asyncio.timeout(INTENT_TIMEOUT):
                with dialogue_log.recognition(event.item_id):
                    decision = await self.classify(self.aliases, event.text, turn.playback.text)
        except TimeoutError:
            decision = "timeout"
        current = (
            self.latest_id == event.item_id
            and self.turns.get(event.item_id) is turn
            and (
                self.speech.current is turn.playback
                or (turn.stopped and self.speech.last is turn.playback)
            )
        )
        dialogue_log.gate_decision(event.item_id, self.mode, decision, current)
        LOG.info(
            "wake_intent turn=%s mode=%s decision=%s current=%s latency_ms=%d",
            event.item_id,
            self.mode,
            decision,
            current,
            (monotonic() - started) * 1000,
        )
        if current and self.mode == "active" and decision == "interrupt":
            self._stop(turn, event, "model")
            if turn.stopped:
                self.forward(event)
        self.turns.pop(event.item_id, None)

    def _discard(self, item_id):
        turn = self.turns.pop(item_id, None)
        if turn and turn.task:
            turn.task.cancel()

    async def clear(self):
        self.turns.clear()
        workers = list(self.workers)
        for task in workers:
            task.cancel()
        if workers:
            await asyncio.gather(*workers, return_exceptions=True)

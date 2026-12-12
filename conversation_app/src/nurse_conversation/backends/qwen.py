"""Qwen Audio and Omni duplex WebSocket. Server VAD owns voice turns; tool continuations
belong to their parent turn. Only the audio device reports playback completion.
"""

import asyncio
import base64
import json
import logging
import re
from collections import deque
from dataclasses import dataclass, field
from urllib.parse import urlsplit
from uuid import uuid4

import httpx
from websockets.asyncio.client import connect
from websockets.exceptions import ConnectionClosed, InvalidStatus, WebSocketException

from .. import events, ports
from ..audio.qwen import QwenAudio
from ..config import QWEN_GESTURES

SILENT_RESPONSE_TIMEOUT = 10

FACE_EXPRESSIONS = {
    "eyes": ("眼睛", "待机", "张望", "待机张望"),
    "serious": ("认真", "严肃"),
    "smile": ("微笑", "笑脸"),
    "wink": ("眨眼", "眨眨眼", "眨一下眼"),
    "think": ("沉思", "思考"),
}


def _face_expression(text):
    match = re.fullmatch(
        r"(?:把|将|让|在)?(?:你的)?(?:脸部屏幕|面部屏幕|显示屏|表情屏|屏幕|脸部?|面部|表情)"
        r"(?:上)?(?:的?表情)?(?:显示|切换|切|换|改|设定|设置|设|变|调)(?:为|成|到)?"
        r"(?:一个|个)?\s*(\w+?)(?:的?表情|模式)?",
        text,
    ) or re.fullmatch(r"(?:显示|做|换|切换|设置)(?:成|为|到)?(?:一个|个)?\s*(\w+?)的?表情", text)
    if not match:
        match = re.fullmatch(
            r"(?:set|change|switch) (?:your |the )?(?:face|screen|face screen|expression|face expression) to (\w+)",
            text,
        ) or re.fullmatch(r"(?:show|display) (?:a )?(\w+) on (?:your |the )?(?:face|screen|face screen)", text)
    if match:
        for name, aliases in FACE_EXPRESSIONS.items():
            if match[1] == name or match[1] in aliases:
                return name
    return None


def explicit_command(text):
    """Match a whole direct command, never a quotation, partial ASR or assistant text."""
    text = text.lower().strip(" \n。！!？?.,，")
    text = re.sub(
        r"^(?:(?:嗯|护理助手|护士|机器人|你好|您好|麻烦你|能不能|能否|可以|请你|请|你|帮我|给我|我想看你|我想让你)[，,\s]*)+",
        "",
        text,
    )
    text = re.sub(r"^please\s+", "", text).rstrip("吧好吗呢")
    if expression := _face_expression(text):
        return "set_face_expression", {"expression": expression}
    if re.fullmatch(
        r"(?:向我|跟我|和我|做一个|做个)?(?:挥(?:一挥|挥|个|一下)?手|招招?手|打个招呼)(?:一下|动作)?|wave(?: at me)?",
        text,
    ):
        return "wave", {}
    salute = re.fullmatch(
        r"(?:用)?(?:[左右]手)?敬(?:个|一?下|一个)?礼|salute(?: with (?:your |the )?(?:left|right) hand)?",
        text,
    )
    if salute:
        return "salute", {"side": "left" if "左" in text or "left" in text else "right"}
    if re.fullmatch(
        r"(?:马上|先)?(?:停|停下|停一下|停止|取消|暂停|别|不要)(?:当前的?)?(?:机械臂|手臂|双臂)?(?:动作|运动|挥挥?手|敬礼|动)?(?:了)?|stop(?: (?:the )?motion)?|cancel(?: motion)?",
        text,
    ):
        return "cancel_motion", {}
    if re.fullmatch(
        r"(?:演示|展示|做一个|做个)(?:一下)?拥抱(?:动作)?|demonstrate (?:a )?hug", text
    ):
        return "hug", {}
    if re.fullmatch(
        r"举起?[左右双]?手|[左右双]手举起|放下[左右双]?臂|(?:回到|恢复)休息姿态|raise (?:your )?(?:left hand|right hand|hands)|return home",
        text,
    ):
        side = "both"
        if "左" in text or "left" in text:
            side = "left"
        elif "右" in text or "right" in text:
            side = "right"
        pose = "hands_up" if "举" in text or "raise" in text else "home"
        return "move_arm", {"pose": pose, "side": side}
    return None


@dataclass
class Response:
    turn: int | None
    needs_parent: bool
    cancelled: bool = False
    done: bool = False
    called: bool = False
    continued: bool = False
    pending: set = field(default_factory=set)
    text: str = ""
    transcript: str = ""
    final: bool = False
    audio: bool = False
    audio_done: bool = False
    tool_started: bool = False
    retry: bool = False


class QwenBackend:
    def __init__(self, settings, input_device, output_device):
        self.settings = settings
        self.devices = input_device, output_device
        self.audio = self.ws = self.runner = None
        self.capture_task = self.play_task = None
        self.closing = False
        self.inbox = asyncio.Queue()
        self.playback = asyncio.Queue(6000)
        self.control = asyncio.Lock()
        self.online = False
        self.speaking = False
        self.turn = 0
        self.notes = deque(maxlen=12)
        self._reset_connection()

    def _reset_connection(self):
        self.turn += 1
        self.invitation = None
        self.responses = {}
        self.parents = {}
        self.item_responses = {}
        self.call_turns = {}
        self.tickets = deque(maxlen=128)
        self.typed_turns = deque(maxlen=128)
        self.need_parent = False
        self.auto_cancel = not self.settings.omni
        self._reset_turn()

    def _reset_turn(self):
        self.user_item = self.user_text = None
        self.voice_turn = self.listening = self.committed = False
        self.audio_started = False
        self.pending_response = None
        self.deadline = None
        self.command = self.command_token = self.command_result = None
        self.timer = None
        self.waiting = []
        self.command_calls = []
        self.jobs = {}
        self.image = None
        self.silent_retry = False
        self.image_commit = None

    @staticmethod
    def _remember(mapping, key, value):
        mapping[key] = value
        if len(mapping) > 512:
            del mapping[next(iter(mapping))]

    def _instructions(self):
        channel = "直接以实时语音回复" if self.session.audio else "直接以文字回复"
        text = (
            self.session.instructions
            + "\n当前通道："
            + channel
            + "。用户指定语言时立即切换。要求今后使用某种语言时，保持到用户另有要求。否则跟随本轮的主要语言："
            "粤语（广东话）用自然口语粤语和粤语发音，普通话用普通话，英语用英语。"
            "工具结果和本地通知也用同一语言转达，不随工具的数据语言切换。"
            "只使用本次提供的工具。遵守角色对环境对话、隐私和动作的授权要求。"
            "每次明确指令只执行一个动作，不做伴随手势。工具返回受理不代表动作完成。"
        )
        if "set_face_expression" in self.tool_names:
            text += (
                "切换脸部屏幕表情必须调用 set_face_expression。只在本轮本地工具返回成功后"
                "确认已提交，失败或未确认时如实说明，不能仅凭回复声称屏幕已切换。"
            )
        if self.notes:
            text += "\n本地任务通知：" + json.dumps(list(self.notes), ensure_ascii=False)
        return text

    async def _send(self, *messages):
        ws = self.ws
        if ws is None:
            return
        for message in messages:
            try:
                await ws.send(json.dumps(message, ensure_ascii=False))
            except ConnectionClosed:
                self.online = False
                return

    def _vad(self):
        if self.settings.vad == "smart_turn_v2":
            return {"type": self.settings.vad}
        return {"type": self.settings.vad, "silence_duration_ms": 600}

    async def _configure(self, initial=False):
        session = {"instructions": self._instructions()}
        if initial:
            tools = [
                {
                    "type": "function",
                    "function": {key: value for key, value in tool.items() if key != "type"},
                }
                for tool in self.session.tools
            ]
            session.update(
                tools=tools,
                modalities=["text", "audio"] if self.session.audio else ["text"],
                input_audio_transcription={"model": "qwen3-asr-flash-realtime"},
                turn_detection=self._vad() if self.session.audio else None,
            )
            voice = self.session.voice or self.settings.voice
            if self.settings.omni:
                session.update(
                    audio={
                        "input": {
                            "format": {
                                "type": "pcm",
                                "sample_rate": 16000,
                                "sample_format": "s16le",
                                "channels": 1,
                                "packing": "interleaved",
                                "channel_layout": "mono",
                            }
                        },
                        "output": {"voice": voice},
                    },
                    video={"input": {"representation_compact": "normal"}},
                    enable_search=False,
                )
            else:
                session.update(voice=voice, input_audio_format="pcm", output_audio_format="pcm")
        await self._send({"type": "session.update", "session": session})

    async def connect(self, session):
        self.session = session
        self.tool_names = {tool["name"] for tool in session.tools}
        self.ready = asyncio.get_running_loop().create_future()
        self.runner = asyncio.create_task(self._network())
        await self.ready

    async def _handshake(self, ws):
        async with asyncio.timeout(10):
            while True:
                event = json.loads(await ws.recv())
                kind = event.get("type")
                if kind == "session.created":
                    self._vad_settings(event)
                    await self._configure(initial=True)
                elif kind == "session.updated":
                    self._vad_settings(event)
                    return
                elif kind == "error" or "code" in event:
                    raise ValueError("Qwen rejected session configuration")

    def _headers(self):
        return {"Authorization": "Bearer " + self.settings.key} if self.settings.key else {}

    async def _network(self):
        logger = logging.getLogger("nurse_conversation.qwen.transport")
        logger.disabled = True
        detail = "Qwen session unavailable"
        try:
            for attempt in range(self.settings.reconnects + 1):
                try:
                    if attempt:
                        await asyncio.sleep(min(2 ** (attempt - 1), 4))
                    async with connect(
                        self.settings.url,
                        additional_headers=self._headers(),
                        logger=logger,
                        max_size=4 * 1024 * 1024,
                        open_timeout=10,
                        close_timeout=2,
                    ) as ws:
                        self.ws = ws
                        await self._handshake(ws)
                        if self.session.audio and self.audio is None:
                            audio = QwenAudio(self.settings.transport, *self.devices)
                            try:
                                await audio.start()
                            except (OSError, ImportError, ValueError):
                                detail = "Qwen microphone or speaker unavailable"
                                break
                            self.audio = audio
                            self.capture_task = asyncio.create_task(self._media(self._capture))
                            self.play_task = asyncio.create_task(self._media(self._play))
                        self.online = True
                        if not self.ready.done():
                            self.ready.set_result(None)
                        else:
                            self.inbox.put_nowait(events.BackendStatus(True, ""))
                        await self._receive(ws)
                except InvalidStatus as exc:
                    if exc.response.status_code in {401, 403}:
                        detail = "Qwen access denied"
                        break
                except (OSError, TimeoutError, WebSocketException):
                    pass
                finally:
                    async with self.control:
                        self.online = False
                        self.ws = None
                        await self._invalidate(False)
                        self._reset_connection()
                if self.closing:
                    return
                self.inbox.put_nowait(events.BackendStatus(False, "Qwen disconnected"))
        except (ValueError, TypeError, KeyError, AttributeError):
            detail = "Qwen returned an invalid or rejected session event"
        if not self.ready.done():
            self.ready.set_exception(ConnectionError(detail))
        else:
            self.inbox.put_nowait(ports.BackendError(detail, fatal=True))

    async def _receive(self, ws):
        while True:
            try:
                async with asyncio.timeout_at(self.deadline):
                    raw = await ws.recv()
            except TimeoutError:
                async with self.control:
                    self.deadline = None
                    response = self.pending_response
                    if (
                        response
                        and response.turn == self.turn
                        and not (
                            response.cancelled
                            or response.done
                            or response.audio
                            or response.text
                            or response.transcript
                            or response.tool_started
                        )
                    ):
                        response.retry = True
                        await self._send({"type": "response.cancel"})
                continue
            async with self.control:
                await self._event(json.loads(raw))

    def _vad_settings(self, event):
        vad = event.get("session", {}).get("turn_detection") or {}
        self.auto_cancel = vad.get("interrupt_response", self.auto_cancel)

    async def _media(self, fn):
        try:
            await fn()
        except (OSError, asyncio.IncompleteReadError):
            self.inbox.put_nowait(ports.BackendError("Qwen audio device disconnected", fatal=True))

    async def _capture(self):
        async for pcm in self.audio.frames():
            if self.online and not self.image_commit:
                if pcm is None:
                    await self._send({"type": "input_audio_buffer.clear"})
                else:
                    await self._send_audio(pcm)

    async def _send_audio(self, pcm):
        await self._send(
            {"type": "input_audio_buffer.append", "audio": base64.b64encode(pcm).decode()}
        )

    async def _play(self):
        while True:
            turn, pcm = await self.playback.get()
            if self.turn != turn:
                continue
            if pcm is None:
                await self.audio.drain()
                self.speaking = False
                self.inbox.put_nowait(events.AssistantSpeechEnded(False))
                continue
            if not self.speaking:
                self.speaking = True
                self.inbox.put_nowait(events.AssistantSpeechStarted())
            await self.audio.write(pcm)
            if self.turn == turn and not self.audio_started:
                self.audio_started = True
                self._start_command()

    async def _invalidate(self, cancel):
        old = self.turn
        self.turn += 1
        if self.timer:
            self.timer.cancel()
        if self.listening:
            self.inbox.put_nowait(events.UserSpeechEnded())
        if self.image_commit:
            self.image_commit.cancel()
            if self.online and self.session.audio:
                await self._send(
                    {"type": "session.update", "session": {"turn_detection": self._vad()}}
                )
        cancel_response = False
        for response in self.responses.values():
            if response.turn in (None, old):
                cancel_response |= response.turn == old and not response.done and not response.cancelled
                response.cancelled = True
        if old in self.tickets:
            self.need_parent = True
            self.tickets.clear()
        self._reset_turn()
        while not self.playback.empty():
            self.playback.get_nowait()
        if self.speaking:
            self.speaking = False
            self.play_task.cancel()
            await asyncio.gather(self.play_task, return_exceptions=True)
            if not self.closing:
                await self.audio.clear()
                self.play_task = asyncio.create_task(self._media(self._play))
            self.inbox.put_nowait(events.AssistantSpeechEnded(True))
        if cancel and cancel_response:
            await self._send({"type": "response.cancel"})

    async def interrupt(self):
        async with self.control:
            await self._invalidate(True)

    async def _create(self, instructions=None):
        self.tickets.append(self.turn)
        message = {"type": "response.create"}
        if instructions:
            if self.settings.omni:
                message["response"] = {"instructions": instructions}
            else:
                await self._text_item(instructions)
        await self._send(message)

    async def _text_item(self, text):
        self.typed_turns.append(self.turn)
        item = {
            "type": "message",
            "role": "user",
            "content": [{"type": "input_text", "text": text}],
        }
        await self._send({"type": "conversation.item.create", "item": item})

    async def send_text(self, text):
        async with self.control:
            if not self.online:
                self.inbox.put_nowait(ports.BackendError("Qwen is reconnecting"))
                return
            await self._invalidate(True)
            self.user_text = text
            await self._text_item(text)
            self._reserve(text)
            await self._create()

    async def inject(self, text, respond):
        async with self.control:
            idle = (
                not self.jobs
                and not self.tickets
                and not self.listening
                and not self.image_commit
                and not any(
                    response.turn == self.turn and (not response.done or response.pending)
                    for response in self.responses.values()
                )
            )
            if respond and idle and self.online:
                await self._invalidate(False)
                await self._create(
                    "用当前对话语言直接转达以下通知，不调用工具：" + json.dumps(text, ensure_ascii=False)
                )
            else:
                self.notes.append(text)
                if self.online:
                    await self._configure()

    async def attach_image(self, jpeg: bytes, note: str) -> str | None:
        if self.settings.omni:
            if len(jpeg) > 192 * 1024:
                raise ports.CameraUnavailable("Qwen image exceeds 256 KiB after encoding")
            self.image = base64.b64encode(jpeg).decode()
            return None

        # Audio has no image input. Keep the observation local to this tool invocation.
        host = urlsplit(self.settings.url).hostname
        image = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode()
        messages = [
            {"role": "system", "content": "简短回答画面中可见的事实，勿推测身份或诊断。"},
            {
                "role": "user",
                "content": [
                    {"type": "image_url", "image_url": {"url": image}},
                    {"type": "text", "text": note},
                ],
            },
        ]
        try:
            async with asyncio.timeout(15), httpx.AsyncClient(trust_env=False, timeout=None) as client:
                reply = await client.post(
                    f"https://{host}/compatible-mode/v1/chat/completions",
                    headers=self._headers(),
                    json={"model": "qwen3-vl-plus", "messages": messages, "max_tokens": 256},
                )
                reply.raise_for_status()
                observation = reply.json()["choices"][0]["message"]["content"]
        except (httpx.HTTPError, TimeoutError, ValueError, KeyError, IndexError, TypeError):
            raise ports.CameraUnavailable("Qwen vision request failed") from None
        if not isinstance(observation, str) or not observation.strip():
            raise ports.CameraUnavailable("Qwen vision returned no observation")
        return observation.strip()

    async def events(self):
        while True:
            yield await self.inbox.get()

    def _bind(self, response, turn):
        if response.cancelled or response.done:
            return
        if response.turn == self.turn and turn != self.turn and self.turn not in self.tickets:
            self.tickets.appendleft(self.turn)
        if turn in self.tickets:
            self.tickets.remove(turn)
        response.turn, response.needs_parent = turn, False
        if turn != self.turn:
            response.cancelled = True
        else:
            self.need_parent = False

    def _link(self, item, turn):
        self._remember(self.parents, item, turn)
        if (response_id := self.item_responses.get(item)) in self.responses:
            self._bind(self.responses[response_id], turn)

    async def _event(self, event):
        kind = event.get("type")
        item_id = event.get("item_id")
        response_id = event.get("response_id") or event.get("response", {}).get("id")
        if kind == "session.updated":
            self._vad_settings(event)
        elif kind == "error" or (not kind and "code" in event):
            if self.image_commit:
                await self._invalidate(False)
            self.inbox.put_nowait(ports.BackendError("Qwen rejected the request"))
        elif kind == "input_audio_buffer.speech_started":
            if item_id and item_id in self.parents:
                return
            await self._invalidate(not self.auto_cancel)
            self.voice_turn = self.listening = True
            self.user_item = item_id
            if item_id:
                self._link(item_id, self.turn)
            self.inbox.put_nowait(events.UserSpeechStarted())
            if self.settings.omni:
                await self._configure()
        elif kind == "input_audio_buffer.speech_stopped":
            if self.listening and (not item_id or not self.user_item or item_id == self.user_item):
                if event.get("reason") == "turn_invalid":
                    await self._invalidate(False)
                    return
                self.listening = False
                self.inbox.put_nowait(events.UserSpeechEnded())
        elif kind == "input_audio_buffer.committed":
            if self.image_commit and item_id:
                self.image_commit.cancel()
                self.image_commit = None
                self._link(item_id, self.turn)
                if self.session.audio:
                    await self._send(
                        {"type": "session.update", "session": {"turn_detection": self._vad()}}
                    )
                await self._create()
            elif (
                self.voice_turn
                and item_id
                and not self.committed
                and (
                    item_id == self.user_item
                    or self.user_item is None
                    and item_id not in self.parents
                )
            ):
                self.committed = True
                self.user_item = item_id
                self._link(item_id, self.turn)
                self.tickets.append(self.turn)
        elif kind in {
            "conversation.item.input_audio_transcription.delta",
            "conversation.item.input_audio_transcription.completed",
        }:
            if not self.voice_turn or not item_id or self.user_text is not None:
                return
            if self.user_item is None and item_id not in self.parents:
                self.user_item = item_id
                self._link(item_id, self.turn)
            if item_id != self.user_item:
                return
            final = kind.endswith("completed")
            text = (
                event.get("transcript", "")
                if final
                else event.get("text", "") + event.get("stash", "")
            )
            self.inbox.put_nowait(ports.Transcript("user", item_id, text, final, replace=True))
            if final:
                self.user_text = text
                self._reserve(text)
                waiting, self.waiting = self.waiting, []
                for args in waiting:
                    await self._dispatch(*args)
        elif (
            kind == "conversation.item.input_audio_transcription.failed"
            and item_id == self.user_item
        ):
            await self._invalidate(True)
            self.inbox.put_nowait(ports.BackendError("Qwen transcription failed"))
        elif kind == "response.created" and response_id:
            if response_id in self.responses:
                return
            turn = self.tickets.popleft() if self.tickets else None
            response = Response(turn, self.need_parent)
            self._remember(self.responses, response_id, response)
            if turn == self.turn and not self.silent_retry and self.session.audio:
                self.pending_response = response
                self.deadline = asyncio.get_running_loop().time() + SILENT_RESPONSE_TIMEOUT
        elif kind == "conversation.item.created":
            item = event.get("item", {})
            if item.get("role") == "user":
                item_id = item.get("id")
                if (
                    item_id
                    and item_id not in self.parents
                    and self.typed_turns
                    and any(part.get("type") == "input_text" for part in item.get("content", []))
                ):
                    turn = self.typed_turns.popleft()
                    self._link(item_id, turn)
                    if turn == self.turn:
                        self.user_item = item_id
                return
            turn = (
                self.call_turns.get(item.get("call_id"))
                if item.get("type") == "function_call_output"
                else None
            )
            if turn is None:
                turn = self.parents.get(event.get("previous_item_id"))
            if turn is not None and item.get("id"):
                self._link(item["id"], turn)
        elif kind == "response.output_item.added" and response_id in self.responses:
            output = event.get("item", {})
            if output.get("type") == "function_call":
                self.responses[response_id].tool_started = True
            item = output.get("id")
            if item:
                self._remember(self.item_responses, item, response_id)
                if item in self.parents:
                    self._bind(self.responses[response_id], self.parents[item])
        elif response_id in self.responses:
            response = self.responses[response_id]
            if item_id in self.parents:
                self._bind(response, self.parents[item_id])
            if response.turn == self.turn and not response.cancelled and not response.needs_parent:
                await self._response(event, kind, response_id, response)

    def _finish_audio(self, response):
        if response.audio and not response.audio_done:
            response.audio_done = True
            self.playback.put_nowait((self.turn, None))

    async def _response(self, event, kind, response_id, response):
        if response.done:
            return
        if response.retry:
            if kind == "response.done":
                response.done = self.silent_retry = True
                await self._create()
            return
        if kind == "response.audio.delta" and self.audio and not response.audio_done:
            try:
                pcm = base64.b64decode(event["delta"], validate=True)
                if len(pcm) % 2:
                    raise ValueError
                if self.playback.qsize() + (len(pcm) + 959) // 960 >= self.playback.maxsize:
                    raise asyncio.QueueFull
                for offset in range(0, len(pcm), 960):
                    self.playback.put_nowait((self.turn, pcm[offset : offset + 960]))
                response.audio |= bool(pcm)
            except (ValueError, TypeError, asyncio.QueueFull):
                await self._invalidate(True)
                self.inbox.put_nowait(ports.BackendError("Invalid or excessive Qwen PCM"))
        elif kind == "response.audio.done" and self.audio:
            self._finish_audio(response)
        elif (
            kind
            in {
                "response.audio_transcript.delta",
                "response.text.delta",
                "response.audio_transcript.done",
                "response.text.done",
            }
            and not response.final
        ):
            final = kind.endswith(".done")
            channel = "transcript" if "audio_transcript" in kind else "text"
            prior = getattr(response, channel)
            setattr(
                response,
                channel,
                event.get(channel, prior) if final else prior + event.get("delta", ""),
            )
            self.inbox.put_nowait(
                ports.Transcript(
                    "assistant",
                    response_id,
                    response.transcript or response.text,
                    final,
                    replace=True,
                )
            )
            response.final = final
            if final:
                offered = re.search(
                    r"(?:我|给您|为您|给你|为你)(挥挥?手|敬个?礼)(?:吗|好吗|好不好)[？?]?$",
                    response.transcript or response.text,
                )
                self.invitation = explicit_command(offered[1]) if offered else None
        elif kind == "response.function_call_arguments.done":
            await self._function_call(response, event)
        elif kind == "response.output_item.done" and event["item"].get("type") == "function_call":
            await self._function_call(response, event["item"])
        elif kind == "response.done":
            result = event.get("response", {})
            if self.pending_response is response:
                self.deadline = None
            if result.get("status") in {"failed", "cancelled", "canceled", "incomplete"}:
                await self._invalidate(False)
                return
            for item in result.get("output", []):
                if item.get("type") == "function_call":
                    await self._function_call(response, item)
            response.done = True
            self._finish_audio(response)
            self.inbox.put_nowait(ports.ResponseDone())
            await self._continue(response)
            if self.session.audio and not (
                self.listening
                or response.audio
                or response.transcript
                or response.text
                or response.tool_started
                or self.silent_retry
            ):
                self.silent_retry = True
                await self._create()

    async def _function_call(self, response, event):
        wire_id, name = event.get("call_id"), event.get("name")
        if not wire_id or not name or wire_id in self.call_turns:
            return
        if event.get("status", "completed") != "completed":
            return
        self._remember(self.call_turns, wire_id, self.turn)
        response.pending.add(wire_id)
        response.called = response.tool_started = True
        try:
            args = json.loads(event["arguments"])
            if not isinstance(args, dict):
                raise TypeError
        except (KeyError, ValueError, TypeError):
            await self._output(response, wire_id, {"error": "invalid tool arguments"})
            return
        if self.voice_turn and self.user_text is None:
            self.waiting.append((response, wire_id, name, args))
        else:
            await self._dispatch(response, wire_id, name, args)

    def _reserve(self, text):
        command = explicit_command(text)
        if self.invitation and re.fullmatch(
            r"(可以|好的?|行|愿意|yes|please do)[。！!. ]*", text, re.IGNORECASE
        ):
            command = self.invitation
        self.invitation = None
        if command and command[0] in self.tool_names:
            self.command = command
            if command[0] not in QWEN_GESTURES or not self.session.audio or self.audio_started:
                self._start_command()
            else:
                self.timer = asyncio.get_running_loop().call_later(0.8, self._start_command)

    def _request(self, name, args, recipients):
        token = uuid4().hex
        turn = self.turn
        self.jobs[token] = recipients
        self.inbox.put_nowait(
            ports.ToolCall(
                token, name, args, lambda: self.turn == turn and self.online and not self.closing
            )
        )
        return token

    def _start_command(self):
        if not self.command or self.command_token:
            return
        if self.command[0] in QWEN_GESTURES and not (
            self.settings.explicit_fallback or self.command_calls
        ):
            return
        self.command_token = self._request(*self.command, self.command_calls)

    async def _dispatch(self, response, wire_id, name, args):
        if name not in self.tool_names or not self.user_text:
            await self._output(response, wire_id, {"error": "tool unavailable for this turn"})
        elif self.command == (name, args):
            if self.command_result is None:
                self.command_calls.append((response, wire_id))
                if not self.settings.explicit_fallback:
                    self._start_command()
            else:
                await self._output(response, wire_id, self.command_result)
        elif name == "set_face_expression" and self.command and self.command[0] == name:
            await self._output(response, wire_id, {"error": "expression differs from user request"})
        elif name in QWEN_GESTURES:
            await self._output(
                response, wire_id, {"error": "a matching explicit gesture request is required"}
            )
        else:
            self._request(name, args, [(response, wire_id)])

    async def send_tool_result(self, call_id, result):
        async with self.control:
            await self._result(call_id, result)

    async def _result(self, call_id, result):
        recipients = self.jobs.pop(call_id, None)
        if recipients is None:
            return
        if call_id == self.command_token:
            self.command_result = result
            if not recipients:
                self.notes.append(f"{self.command[0]}: {json.dumps(result, ensure_ascii=False)}")
                await self._configure()
        for response, wire_id in recipients:
            await self._output(response, wire_id, result)

    async def _output(self, response, wire_id, result):
        if response.turn != self.turn or response.cancelled:
            return
        item = {
            "type": "function_call_output",
            "call_id": wire_id,
            "output": json.dumps(result, ensure_ascii=False),
        }
        await self._send({"type": "conversation.item.create", "item": item})
        response.pending.discard(wire_id)
        await self._continue(response)

    async def _continue(self, response):
        if (
            response.done
            and response.called
            and not response.pending
            and not response.continued
            and response.turn == self.turn
        ):
            response.continued = True
            if self.image:
                image, self.image = self.image, None
                self.image_commit = asyncio.create_task(self._image_timeout(self.turn))
                if self.session.audio:
                    await self._send(
                        {"type": "session.update", "session": {"turn_detection": None}}
                    )
                await self._send_audio(bytes(3200))
                await self._send(
                    {"type": "input_image_buffer.append", "image": image},
                    {"type": "input_audio_buffer.commit"},
                )
            else:
                await self._create()

    async def _image_timeout(self, turn):
        await asyncio.sleep(5)
        async with self.control:
            if self.turn == turn:
                self.image_commit = None
                if self.session.audio:
                    await self._send(
                        {"type": "session.update", "session": {"turn_detection": self._vad()}}
                    )
                self.inbox.put_nowait(ports.BackendError("Qwen image submission timed out"))

    async def close(self):
        self.closing = True
        if self.ws:
            await self.ws.close()
        tasks = [task for task in (self.runner, self.capture_task, self.play_task) if task]
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if self.audio:
            await self.audio.close()

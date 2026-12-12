"""One Tencent real-time recognition stream per locally delimited microphone turn."""

import asyncio
from collections import deque
from contextvars import copy_context
import logging
from secrets import randbelow
from uuid import uuid4

import websocket

from .. import dialogue_log
from ..ports import BackendError, InputDiscarded, SpeechStarted, Transcript
from .tencent_sdk.credential import Credential
from .tencent_sdk.speech_recognizer import (
    OPENED,
    STARTED,
    SpeechRecognitionListener,
    SpeechRecognizer,
)

BYTES_PER_SECOND = 16_000 * 2
PACKET_BYTES = BYTES_PER_SECOND // 5  # 200 ms
END_GRACE = 0.3
IO_TIMEOUT = 5
LOG = logging.getLogger(__name__)


class _Turn(SpeechRecognitionListener):
    def __init__(self, app_id, credential, engine, emit, commit):
        self.loop = asyncio.get_running_loop()
        self.started = self.loop.time()
        self.emit, self.commit = emit, commit
        self.recognizer = SpeechRecognizer(app_id, credential, engine, self)
        self.recognizer.voice_id = uuid4().hex
        self.context = copy_context()
        self.request = dialogue_log.model("asr", item_id=self.recognizer.voice_id, model=engine)
        self.recognizer.set_voice_format(1)
        self.recognizer.set_need_vad(1)
        self.recognizer.set_convert_num_mode(1)
        self.recognizer.set_nonce(randbelow(9_999_999_999) + 1)
        self.packets = asyncio.Queue()
        self.buffer = bytearray()
        self.sentences = {}
        self.finals = set()
        self.final_text = ""
        self.finished = False
        self.ending = False

    def append(self, pcm):
        self.buffer.extend(pcm)
        while len(self.buffer) >= PACKET_BYTES:
            if self.packets.qsize() >= IO_TIMEOUT * 5:
                self.fail("音频上行积压，本轮已丢弃")
                return
            self.packets.put_nowait(bytes(self.buffer[:PACKET_BYTES]))
            del self.buffer[:PACKET_BYTES]

    def finish_input(self):
        self.ending = True
        if self.buffer:
            self.packets.put_nowait(bytes(self.buffer))
        self.packets.put_nowait(None)

    # The SDK invokes these on its receiver thread. All turn state belongs to the loop.
    def on_recognition_result_change(self, response):
        self.loop.call_soon_threadsafe(self._sentence, response["result"])

    on_sentence_begin = on_recognition_result_change
    on_sentence_end = on_recognition_result_change

    def _sentence(self, result):
        index = result["index"]
        if self.finished or index in self.finals:
            return
        self.sentences[index] = result["voice_text_str"]
        if result["slice_type"] == 2:
            self.finals.add(index)
        text = "".join(self.sentences[i] for i in sorted(self.sentences))
        self.emit(
            Transcript("user", self.recognizer.voice_id, text, False, replace=True)
        )

    def on_recognition_complete(self, response):
        self.loop.call_soon_threadsafe(self._complete, context=self.context)

    def _complete(self):
        if self.finished:
            return
        if not self.ending or self.sentences.keys() != self.finals:
            self.fail("识别流提前结束")
            return
        self.finished = True
        self.final_text = "".join(
            self.sentences[i] for i in sorted(self.finals)
        ).strip()
        self.request.finish(status="completed" if self.final_text else "empty", text=self.final_text)
        if not self.final_text:
            self.emit(InputDiscarded(self.recognizer.voice_id))
        self.commit()

    def on_fail(self, response):
        code = response["code"]
        self.loop.call_soon_threadsafe(
            self.fail, f"服务拒绝识别（{code}）" if isinstance(code, int) else "服务拒绝识别"
        )

    def fail(self, detail):
        if not self.finished:
            self.request.finish(status="failed", message=detail)
            self.finished = True
            LOG.warning("腾讯 STT %s %.2fs", detail, self.loop.time() - self.started)
            self.emit(InputDiscarded(self.recognizer.voice_id))
            self.emit(BackendError(f"Tencent ASR: {detail}"))

    async def run(self):
        sdk = self.recognizer
        try:
            sdk.start()  # Spawns the SDK receive thread; performs no network I/O here.
            async with asyncio.timeout(IO_TIMEOUT):
                while sdk.status == STARTED and not self.finished:
                    await asyncio.sleep(0.02)
            next_packet = self.loop.time()
            while not self.finished and sdk.status == OPENED:
                # The SDK reports transport failures through status, including while idle.
                try:
                    packet = await asyncio.wait_for(self.packets.get(), timeout=0.2)
                except TimeoutError:
                    continue
                if packet is None:
                    async with asyncio.timeout(IO_TIMEOUT):
                        await asyncio.to_thread(sdk.stop)
                    break
                await asyncio.sleep(max(0, next_packet - self.loop.time()))
                if self.finished:
                    break
                next_packet = self.loop.time() + len(packet) / BYTES_PER_SECOND
                async with asyncio.timeout(IO_TIMEOUT):
                    await asyncio.to_thread(sdk.write, packet)
            self.fail("连接在整轮终稿前关闭")
        except TimeoutError:
            self.fail("识别连接或收尾超时")
        except (OSError, websocket.WebSocketException):
            self.fail("识别连接中断")
        finally:
            self.finished = True
            if sdk.ws is not None and sdk.wst.is_alive():
                await asyncio.to_thread(sdk.ws.close, timeout=0)


class TencentAsrStream:
    def __init__(self, app_id, secret_id, secret_key, engine="16k_zh_en_2.0"):
        self.engine = engine
        self.app_id = app_id
        self.credential = Credential(secret_id, secret_key)
        self.preroll = deque(maxlen=10)  # ten 20 ms microphone frames
        self.active = None
        self.tail = None
        self.workers = {}
        self.pending = deque()
        self.transport_settings = None

    async def open(self, emit):
        self.emit = emit
        # websocket-client uses this timeout for its worker thread's TCP/TLS handshake.
        logger = logging.getLogger("websocket")
        self.transport_settings = (websocket.getdefaulttimeout(), logger.disabled)
        websocket.setdefaulttimeout(IO_TIMEOUT)
        # Transport errors can contain the signed handshake URL. The turn emits safe diagnostics.
        logger.disabled = True

    def _commit_ready(self):
        while self.pending and self.pending[0].finished:
            turn = self.pending.popleft()
            if turn.final_text:
                LOG.info("腾讯 STT 终稿 %.2fs", turn.loop.time() - turn.started)
                self.emit(
                    Transcript("user", turn.recognizer.voice_id, turn.final_text, True)
                )

    def _worker_done(self, worker):
        self.workers.pop(worker)
        self._commit_ready()

    async def user_speech(self, active):
        if self.tail is not None:
            self.tail.cancel()
            self.tail = None
        if active and self.active is None:
            turn = _Turn(self.app_id, self.credential, self.engine, self.emit, self._commit_ready)
            self.active = turn
            self.pending.append(turn)
            for frame in self.preroll:
                turn.append(frame)
            self.preroll.clear()
            self.emit(SpeechStarted(turn.recognizer.voice_id))
            worker = asyncio.create_task(turn.run())
            self.workers[worker] = turn
            worker.add_done_callback(self._worker_done)
        elif not active and self.active is not None:
            self.tail = asyncio.get_running_loop().call_later(END_GRACE, self._end)

    def _end(self):
        turn, self.active = self.active, None
        self.tail = None
        if not turn.finished:
            turn.finish_input()

    async def send(self, pcm16k):
        if self.active is None:
            self.preroll.append(pcm16k)
        elif not self.active.finished:
            self.active.append(pcm16k)

    async def end_segment(self):
        if self.tail is not None:
            self.tail.cancel()
            self.tail = None
        self.preroll.clear()
        self.active = None
        self.pending.clear()
        workers = list(self.workers.items())
        for worker, turn in workers:
            turn.request.finish(status="interrupted")
            turn.finished = True
            worker.cancel()
        if workers:
            await asyncio.gather(
                *(worker for worker, _ in workers), return_exceptions=True
            )

    async def close(self):
        await self.end_segment()
        if self.transport_settings:
            timeout, disabled = self.transport_settings
            websocket.setdefaulttimeout(timeout)
            logging.getLogger("websocket").disabled = disabled
            self.transport_settings = None

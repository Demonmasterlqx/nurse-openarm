import asyncio
import json
import unittest
from uuid import UUID

from websockets.asyncio.server import serve

from probe import FRAME, probe


class TestProbe(unittest.IsolatedAsyncioTestCase):
    async def run_peer(self, duplicate=False):
        speech = b'\x01\x00' * (FRAME // 2)
        silence = bytes(FRAME)

        async def peer(ws):
            self.assertEqual(json.loads(await ws.recv()), dict(
                mode="2pass", chunk_size=[5, 10, 5], chunk_interval=10, wav_name="openarm",
                is_speaking=True, wav_format="pcm", audio_fs=16000, itn=True,
            ))
            name = "openarm"

            async def result(mode, text):
                await ws.send(json.dumps(dict(mode=mode, text=text, wav_name=name)))

            voiced = finals = 0
            async for packet in ws:
                if packet == speech:
                    voiced += 1
                    if voiced == 1:
                        await result("2pass-online", "你")
                elif packet == silence:
                    if voiced:
                        self.assertEqual(voiced, 2)
                        voiced = 0
                        finals += 1
                        await result("2pass-offline", " ")
                        await result("2pass-offline", "你好")
                        if duplicate:
                            await result("2pass-offline", "重复")
                            await ws.wait_closed()
                            return
                else:
                    self.assertEqual((finals, voiced), (2, 2))
                    self.assertEqual(json.loads(packet), {"is_speaking": False})
                    restart = json.loads(await ws.recv())
                    self.assertEqual(restart, {"is_speaking": True, "wav_name": UUID(restart["wav_name"]).hex})
                    await result("2pass-offline", "旧句")
                    name, voiced = restart["wav_name"], 0

        async with serve(peer, "127.0.0.1", 0, max_queue=None) as server:
            port = server.sockets[0].getsockname()[1]
            async with asyncio.timeout(8):
                await probe(f"ws://127.0.0.1:{port}", speech * 2, 3)

    async def test_reset(self):
        await self.run_peer()

    async def test_duplicate_final_fails(self):
        with self.assertRaises(ExceptionGroup) as failure:
            await self.run_peer(duplicate=True)
        self.assertIn("got 2", str(failure.exception.exceptions[0]))

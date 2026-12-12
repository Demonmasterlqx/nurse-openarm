"""Qwen duplex media: 16 kHz mono capture and independently cancellable 24 kHz playback."""

import asyncio
from contextlib import suppress

import numpy as np


def convert(pcm, rate, target, channels=1):
    if rate == target and channels == 1:
        return pcm
    samples = np.frombuffer(pcm, dtype="<i2")
    if channels == 2:
        samples = samples.reshape(-1, 2).mean(axis=1)
    positions = np.arange(round(len(samples) * target / rate)) * rate / target
    return np.interp(positions, np.arange(len(samples)), samples).round().astype("<i2").tobytes()


class QwenAudio:
    def __init__(self, transport, input_device, output_device):
        self.pulse = transport == "pulse_native"
        self.input_device, self.output_device = input_device, output_device
        self.input = self.output = None
        self.errors = (OSError, asyncio.IncompleteReadError)

    async def _open(self, capture):
        rate = 16000 if capture else 24000
        device = self.input_device if capture else self.output_device
        if self.pulse:
            args = [
                "parec" if capture else "pacat",
                "--raw",
                "--format=s16le",
                f"--rate={rate}",
                "--channels=1",
                "--latency-msec=80",
            ]
            if device:
                args.append("--device=" + device)
            pipe = {"stdout" if capture else "stdin": asyncio.subprocess.PIPE}
            proc = await asyncio.create_subprocess_exec(
                *args, **pipe, stderr=asyncio.subprocess.DEVNULL
            )
            return proc, rate, 1

        import sounddevice as sd

        self.errors = (sd.PortAudioError,)
        device = int(device) if device.isdecimal() else device or None
        factory = sd.RawInputStream if capture else sd.RawOutputStream
        for hz in dict.fromkeys((rate, 48000, 44100)):
            for channels in (1, 2):
                try:
                    stream = factory(
                        device=device,
                        samplerate=hz,
                        channels=channels,
                        dtype="int16",
                        blocksize=hz // 50,
                        latency="low",
                    )
                except sd.PortAudioError:
                    continue
                try:
                    stream.start()
                except sd.PortAudioError:
                    stream.close()
                    continue
                return stream, hz, channels
        raise OSError("Qwen audio device does not support the required PCM formats")

    async def start(self):
        self.input, self.input_rate, self.channels = await self._open(True)
        try:
            self.output, self.output_rate, self.output_channels = await self._open(False)
        except (OSError, ValueError, asyncio.CancelledError):
            await self.close()
            raise

    async def _transfer(self, stream, operation, data):
        transfer = asyncio.create_task(asyncio.to_thread(operation, data))
        try:
            return await asyncio.shield(transfer)
        except asyncio.CancelledError:
            stream.abort()
            await asyncio.gather(transfer, return_exceptions=True)
            raise

    async def frames(self):
        while True:
            frames = self.input_rate // 50
            try:
                if self.pulse:
                    pcm = await self.input.stdout.readexactly(2 * frames)
                else:
                    data, _ = await self._transfer(self.input, self.input.read, frames)
                    pcm = bytes(data)
            except self.errors:
                await self._close_stream(self.input)
                self.input = None
                await asyncio.sleep(0.25)
                self.input, self.input_rate, self.channels = await self._open(True)
                yield None
                continue
            yield convert(pcm, self.input_rate, 16000, self.channels)

    async def write(self, pcm):
        try:
            await self._write(pcm)
        except self.errors:
            await self._reopen_output()
            try:
                await self._write(pcm)
            except self.errors as exc:
                raise OSError("Qwen playback failed") from exc

    async def _write(self, pcm):
        if self.pulse:
            self.output.stdin.write(pcm)
            await self.output.stdin.drain()
            await asyncio.sleep(len(pcm) / 48000)
        else:
            pcm = convert(pcm, 24000, self.output_rate)
            if self.output_channels == 2:
                pcm = np.frombuffer(pcm, dtype="<i2").repeat(2).tobytes()
            await self._transfer(self.output, self.output.write, pcm)

    async def drain(self):
        await asyncio.sleep(0.08 if self.pulse else self.output.latency)

    async def _close_stream(self, stream):
        if self.pulse:
            if stream.returncode is None:
                with suppress(ProcessLookupError):
                    stream.terminate()
            await stream.wait()
        else:
            try:
                stream.abort()
            finally:
                stream.close()

    async def _reopen_output(self):
        await self._close_stream(self.output)
        self.output = None
        self.output, self.output_rate, self.output_channels = await self._open(False)

    async def clear(self):
        if self.pulse:
            await self._reopen_output()
        else:
            try:
                self.output.abort()
                self.output.start()
            except self.errors:
                await self._reopen_output()

    async def close(self):
        for stream in (self.output, self.input):
            if stream is not None:
                await self._close_stream(stream)
        self.output = self.input = None

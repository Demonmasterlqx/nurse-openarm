from time import monotonic
from unittest.mock import Mock

import pytest

from nurse_conversation.audio.stream import AudioStream, MAX_INPUT_FRAMES
from nurse_conversation.event_bus import EventBus
from nurse_conversation.events import UserSpeechStarted, UserSpeechEnded
from nurse_conversation.ports import FRAME_BYTES


async def test_vad_continues_during_backpressure_and_discards_old_turn(monkeypatch):
    import nurse_conversation.audio.stream as stream

    vad = Mock()
    monkeypatch.setattr(stream, "SileroVad", lambda: vad)
    monkeypatch.setattr(stream.sd, "RawStream", Mock())
    bus = EventBus()
    events = bus.subscribe()
    audio = AudioStream("", "", bus, True)
    audio.stream.start.assert_not_called()
    vad.update.return_value = None
    pcm = bytes(FRAME_BYTES)
    for _ in range(MAX_INPUT_FRAMES):
        audio._capture(pcm, monotonic())
    vad.update.return_value = "start"
    audio._capture(pcm, monotonic())
    assert isinstance(events.get_nowait(), UserSpeechStarted)
    frames = audio.frames()
    assert await anext(frames) is None
    vad.update.return_value = "end"
    audio._capture(pcm, monotonic())
    assert isinstance(events.get_nowait(), UserSpeechEnded)
    fresh = b"\x01\0" * (FRAME_BYTES // 2)
    vad.update.return_value = None
    audio._capture(fresh, monotonic())
    assert await anext(frames) == fresh
    await audio.close()


async def test_audio_gap_without_local_turn_boundary_ends_stream(monkeypatch):
    import nurse_conversation.audio.stream as stream

    monkeypatch.setattr(stream.sd, "RawStream", Mock())
    audio = AudioStream("", "", EventBus(), False)
    for _ in range(MAX_INPUT_FRAMES + 1):
        audio._capture(bytes(FRAME_BYTES), monotonic())
    frames = audio.frames()
    assert await anext(frames) is None
    with pytest.raises(ConnectionError, match="重新连接"):
        await anext(frames)
    await audio.close()


async def test_expired_capture_is_cleared_even_below_queue_limit(monkeypatch):
    import nurse_conversation.audio.stream as stream

    monkeypatch.setattr(stream.sd, "RawStream", Mock())
    vad = Mock()
    monkeypatch.setattr(stream, "SileroVad", lambda: vad)
    audio = AudioStream("", "", EventBus(), True)
    audio._capture(bytes(FRAME_BYTES), monotonic() - 1)
    frames = audio.frames()
    assert await anext(frames) is None
    vad.update.return_value = "end"
    audio._capture(bytes(FRAME_BYTES), monotonic())
    fresh = b"\x02\0" * (FRAME_BYTES // 2)
    vad.update.return_value = None
    audio._capture(fresh, monotonic())
    assert await anext(frames) == fresh
    await audio.close()


async def test_device_conversion_preserves_microphone_frames_and_stereo_playback(monkeypatch):
    import nurse_conversation.audio.stream as stream

    def open_device(**settings):
        assert settings["device"] == (3, 4)
        if (settings["samplerate"], settings["channels"]) != (48000, (2, 2)):
            raise stream.sd.PortAudioError("unsupported")
        assert settings["blocksize"] == 960
        return Mock()

    monkeypatch.setattr(stream.sd, "RawStream", open_device)
    audio = AudioStream("3", "4", EventBus(), False)
    audio._capture(b"\x01\0\x03\0" * 960, monotonic())
    assert await anext(audio.frames()) == b"\x02\0" * 480
    await audio.play(b"\x04\0" * 480)
    assert audio.playback == b"\x04\0" * 1920
    await audio.close()

import wave
from itertools import chain, repeat
from pathlib import Path

import numpy as np
from nurse_conversation.audio.vad import SileroVad
from nurse_conversation.ports import FRAME_BYTES, FRAME_SAMPLES


def test_silero_synthetic_speech():
    # Synthesized with FFmpeg flite, voice slt, text "Hello nurse".
    with wave.open(str(Path(__file__).with_name("data") / "hello.wav")) as clip:
        assert (clip.getframerate(), clip.getsampwidth(), clip.getnchannels()) == (24000, 2, 1)
        speech = clip.readframes(clip.getnframes())
    silence = bytes(FRAME_BYTES)
    frames = (
        speech[i : i + FRAME_BYTES].ljust(FRAME_BYTES, b"\0")
        for i in range(0, len(speech), FRAME_BYTES)
    )
    vad = SileroVad()
    assert all(vad.update(silence) is None for _ in range(30))
    changes = [
        (i, change)
        for i, pcm in enumerate(chain(frames, repeat(silence, 60)))
        if (change := vad.update(pcm))
    ]
    assert [event for _, event in changes] == ["start", "end"]
    assert changes[0][0] < len(speech) / FRAME_BYTES
    assert (changes[1][0] - changes[0][0]) * 0.02 >= 0.3


def test_window_hysteresis(monkeypatch):
    vad = SileroVad()
    scores = iter([0.9, 0.9, 0.5, 0.9, 0.9, 0.9] + [0.2] * 9 + [0.35] + [0.2] * 10)
    windows = 0

    def predict(_, inputs):
        nonlocal windows
        windows += 1
        assert inputs["input"].shape == (1, 64 + 512)
        return np.array([[next(scores)]]), inputs["state"]

    monkeypatch.setattr(vad.model, "run", predict)
    changes = []
    while windows < 26:
        change = vad.update(bytes(FRAME_SAMPLES * 2))
        if change:
            changes.append((windows, change))
    assert changes == [(6, "start"), (26, "end")]


def test_model_receives_continuous_16khz_windows(monkeypatch):
    vad = SileroVad()
    windows = []

    def predict(_, inputs):
        windows.append(inputs["input"][0])
        return np.array([[0.0]]), inputs["state"]

    monkeypatch.setattr(vad.model, "run", predict)
    rng = np.random.default_rng(42)
    pcm = rng.integers(-32768, 32768, size=8 * FRAME_SAMPLES, dtype="<i2")
    for frame in pcm.reshape(-1, FRAME_SAMPLES):
        vad.update(frame.tobytes())

    expected = np.interp(np.arange(0, len(pcm), 1.5), np.arange(len(pcm)), pcm) / 32768
    np.testing.assert_array_equal(np.concatenate([w[64:] for w in windows]), expected)
    for i, window in enumerate(windows):
        context = windows[i - 1][-64:] if i else np.zeros(64)
        np.testing.assert_array_equal(window[:64], context)

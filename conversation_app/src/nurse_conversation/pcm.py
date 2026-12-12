"""Mono PCM16 conversion for microphone capture, VAD and speaker playback."""

import numpy as np


def convert(pcm, rate, target, channels=1):
    if rate == target and channels == 1:
        return pcm
    samples = np.frombuffer(pcm, dtype="<i2")
    if channels == 2:
        samples = samples.reshape(-1, 2).mean(axis=1)
    positions = np.arange(round(len(samples) * target / rate)) * rate / target
    return np.interp(positions, np.arange(len(samples)), samples).round().astype("<i2").tobytes()


def samples_16khz(pcm: bytes) -> np.ndarray:
    """Interpolate one 20 ms PCM16 frame at input positions 0, 1.5, 3, ..."""
    samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32)
    midpoints = (samples[1::3] + samples[2::3]) * 0.5
    return np.column_stack((samples[::3], midpoints)).ravel()

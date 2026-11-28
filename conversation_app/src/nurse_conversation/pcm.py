"""Sample conversion shared by the 24 kHz microphone consumers."""

import numpy as np


def samples_16khz(pcm: bytes) -> np.ndarray:
    """Interpolate one 20 ms PCM16 frame at input positions 0, 1.5, 3, ..."""
    samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32)
    midpoints = (samples[1::3] + samples[2::3]) * 0.5
    return np.column_stack((samples[::3], midpoints)).ravel()

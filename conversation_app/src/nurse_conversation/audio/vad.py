"""Silero VAD (ONNX, CPU).  Coupling: none beyond onnxruntime.  Stage 3.

Resamples 24 kHz frames to 16 kHz, runs Silero in 512-sample windows and
applies hysteresis: speech starts after 3 consecutive windows above 0.5,
ends after 300 ms below 0.35.
"""

from pathlib import Path

import numpy as np
import onnxruntime as ort


class SileroVad:
    def __init__(self) -> None:
        path = Path(__file__).with_name("models") / "silero_vad_16k_op15.onnx"
        options = ort.SessionOptions()
        options.inter_op_num_threads = options.intra_op_num_threads = 1
        self.model = ort.InferenceSession(str(path), options, providers=["CPUExecutionProvider"])
        self.rate = np.array(16000, dtype=np.int64)
        self.state = np.zeros((2, 1, 128), dtype=np.float32)
        self.context = np.zeros(64, dtype=np.float32)
        self.pending = np.empty(0, dtype=np.float32)
        self.speaking = False
        self.windows = 0

    def update(self, pcm: bytes) -> str | None:
        """Feed one 20 ms frame. Returns "start", "end" or None."""
        samples = np.frombuffer(pcm, dtype="<i2").astype(np.float32) / 32768
        # At 16 kHz the sampling positions in each 24 kHz frame are 0, 1.5, 3, 4.5, ...
        midpoints = (samples[1::3] + samples[2::3]) * 0.5
        frame = np.column_stack((samples[::3], midpoints)).ravel()
        self.pending = np.concatenate((self.pending, frame))
        if len(self.pending) < 512:
            return None
        window, self.pending = self.pending[:512], self.pending[512:]
        inputs = np.concatenate((self.context, window))[None, :]
        score, self.state = self.model.run(
            None, {"input": inputs, "sr": self.rate, "state": self.state}
        )
        self.context = window[-64:]
        p = score.item()
        if self.speaking:
            self.windows = self.windows + 1 if p < 0.35 else 0
            if self.windows * 512 >= 4800:  # 300 ms at 16 kHz
                self.speaking = False
                self.windows = 0
                return "end"
        else:
            self.windows = self.windows + 1 if p > 0.5 else 0
            if self.windows == 3:
                self.speaking = True
                self.windows = 0
                return "start"
        return None

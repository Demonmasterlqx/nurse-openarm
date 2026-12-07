#!/usr/bin/python3
"""Compare independent feedback and PCM sink deliveries with the formal ROS timeline."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

from openarm_care_motions.dances import DANCES, frames
from openarm_care_motions.score import RATE
from openarm_care_motions.trajectory import generate


def measure(directory):
    events = [json.loads(line) for line in (directory / "events.jsonl").read_text().splitlines()]
    recording = np.load(directory / "feedback.npz")
    q, v, stamp = (recording[k] for k in ("q", "v", "stamp_ns"))
    command_file = directory / "feedback.commands.json"
    commands = json.loads(command_file.read_text())
    if any(c["header_ns"] and c["header_ns"] <= c["source_ns"] for c in commands):
        raise ValueError("a trajectory was published with a past header stamp")
    rows = []
    for scheduled in (e for e in events if e["event"] == "scheduled"):
        n, start = scheduled["id"], scheduled["start_ns"]
        (begin,) = [e for e in events if e["event"] == "begin" and e["id"] == n]
        speed = begin["speed_scale"]
        dance, path = DANCES[n], generate(frames(n), speed)
        audio = [e for e in events if e["id"] == n and e["event"] == "pcm"]
        (done,) = [e for e in events if e["id"] == n and e["event"] == "complete"]
        elapsed = (stamp - start) * 1e-9
        during = (elapsed >= 0) & (elapsed <= path.times[-1])
        errors = abs(q[during, :14] - path.spline(elapsed[during])[:, :14])
        pair = [c for c in commands if c["header_ns"] == start]
        if sorted(c["side"] for c in pair) != ["left", "right"]:
            raise ValueError(f"{n} missing paired trajectory headers")
        ready = np.flatnonzero(stamp <= min(c["source_ns"] for c in pair))[-1]
        end = np.flatnonzero(elapsed >= path.times[-1])[0]
        row = dict(
            id=n,
            title=dance.title,
            start_ns=start,
            complete_ns=done["ros_ns"],
            duration_s=path.times[-1],
            arrival_s=(done["ros_ns"] - start) * 1e-9,
            tracking_rad=errors.max(),
            tracking_left_rad=errors[:, :7].max(),
            tracking_right_rad=errors[:, 7:].max(),
            max_feedback_gap_s=np.diff(elapsed[during]).max(),
            entry_rad=abs(q[ready, :14] - path.spline(0)[:14]).max(),
            entry_speed=abs(v[ready]).max(),
            aperture_m=q[ready, 14:].tolist(),
            aperture_drift_m=abs(q[during, 14:] - q[ready, 14:]).max(),
            publication_lead_s=min(start - c["source_ns"] for c in pair) * 1e-9,
            speed_scale=speed,
            entry_sample_ns=int(stamp[ready]),
            end_error_rad=abs(q[end, :14] - path.spline(path.times[-1])[:14]).max(),
            end_speed_rad_s=abs(v[end]).max(),
            landmarks=[],
        )
        for beat, label in dance.markers:
            target = dance.seconds(beat) / speed
            # Fit the timestamp of the entire local pose change, including approach and departure.
            # A single nearest pose is ambiguous at a reversal or held accent.
            window = abs(elapsed - target) <= 0.40 / speed
            joints = (
                slice(0, 7)
                if label.startswith("左")
                else slice(7, 14)
                if label.startswith("右")
                else slice(0, 14)
            )
            t, measured = elapsed[window], q[window, joints]
            amplitude = np.ptp(measured, axis=0).max()
            if amplitude < 0.001:
                raise ValueError(f"{n} {label}: static measurement window")

            def residual(lag):
                return np.mean((measured - path.spline(t - lag)[:, joints]) ** 2)

            fit = minimize_scalar(residual, bounds=(-0.35, 0.35), method="bounded")
            (pcm,) = [e for e in audio if e["label"] == label]
            # Sink stamps refer to the leading sample of each PCM buffer.
            file_s = round(target * RATE) / RATE
            sink_s = (pcm["sink_ns"] - start - pcm["pts_ns"]) * 1e-9 + file_s
            motion_minus_audio = (target + fit.x) - sink_s
            row["landmarks"].append(
                dict(
                    beat=beat,
                    label=label,
                    target_s=target,
                    measured_s=target + fit.x,
                    motion_error_s=fit.x,
                    motion_minus_audio_s=motion_minus_audio,
                    fit_rms_rad=float(np.sqrt(fit.fun)),
                    observed_span_rad=amplitude,
                    wav_s=file_s,
                    sink_s=sink_s,
                    sink_error_s=sink_s - target,
                )
            )
            if max(abs(fit.x), abs(sink_s - target), abs(motion_minus_audio)) > 0.2:
                raise ValueError(f"{n} {label}: marker outside tolerance")
        rows.append(row)
    return rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    print(json.dumps(measure(p.parse_args().run), indent=2, ensure_ascii=False))

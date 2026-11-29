from ament_index_python.packages import get_package_share_path
import numpy as np
import yaml

from .design import AMPLITUDE, CYCLES, HEIGHT, REACH, handover, wave
from .model import Model
from .trajectory import ACTION_PROFILES, MIRROR, SIDED

NAMES = tuple(ACTION_PROFILES)


def load(
    name, model=None, *, side="right", reach=REACH, height=HEIGHT, amplitude=AMPLITUDE, cycles=CYCLES
):
    directory = get_package_share_path("openarm_care_motions") / "config/motions"
    with (directory / f"{name}.yaml").open() as f:
        frames = yaml.safe_load(f)["frames"]
    if name == "handover" and (reach, height) != (REACH, HEIGHT):
        frames = handover(model or Model(), reach, height)
    if name == "wave" and (amplitude, cycles) != (AMPLITUDE, CYCLES):
        frames = wave(model or Model(), amplitude, cycles)
    if side == "left" and name in SIDED:
        for f in frames:
            f["left"], f["right"] = (np.multiply(MIRROR, f[k]).tolist() for k in ("right", "left"))
            f["grippers"].reverse()
    return frames
